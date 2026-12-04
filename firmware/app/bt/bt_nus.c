/* Bluetooth LE NUS link to SW Maps (bt_nus.h). */
#include "bt_nus.h"

#include <stdio.h>
#include <string.h>

#include "btstack.h"
#include "hardware/sync.h"
#include "pico/async_context.h"
#include "pico/cyw43_arch.h"
#include "pico/time.h"
#include "pico/unique_id.h"

#include "opengins.h" /* the GATT database, generated from opengins.gatt */
#include "rtcm_frame.h"

/* RTCM in: 4 KB is several seconds at SW Maps' 1-3 kB/s. Written in the
 * background interrupt, read in the main loop (single producer, single
 * consumer). */
#define RX_RING   4096u
/* NMEA out: GGA, RMC and GST at 10 Hz (about 2 kB/s) and the receiver's
 * GSA and GSV once a second (about 2.5 kB in one burst): a second of both. */
#define TX_RING   8192u
#define RX_PER_POLL 1024u
/* A long write (Prepare Write + Execute Write, what Android does for a write
 * with response longer than MTU - 3) is put together here; 512 is the most an
 * attribute value can be. */
#define PREP_MAX  512u

/* The handles of the Nordic UART Service, from opengins.gatt. */
#define NUS_RX_HANDLE   ATT_CHARACTERISTIC_6E400002_B5A3_F393_E0A9_E50E24DCCA9E_01_VALUE_HANDLE
#define NUS_TX_HANDLE   ATT_CHARACTERISTIC_6E400003_B5A3_F393_E0A9_E50E24DCCA9E_01_VALUE_HANDLE
#define NUS_TX_CCC      ATT_CHARACTERISTIC_6E400003_B5A3_F393_E0A9_E50E24DCCA9E_01_CLIENT_CONFIGURATION_HANDLE

/* Advertising every 100 ms (units of 0.625 ms). */
#define ADV_INTERVAL 160u

static eth_rtcm_out_fn s_rtcm_out;
static rtcm_frame_t    s_rtcm;

static uint8_t           s_rx[RX_RING];
static volatile uint32_t s_rx_head, s_rx_tail; /* head: interrupt, tail: main loop */
static volatile uint64_t s_rx_last_us;

static uint8_t  s_tx[TX_RING];
static uint32_t s_tx_head, s_tx_tail; /* under the async-context lock */
static bool     s_tx_pending;         /* a can-send-now request is out */
static bool     s_tx_mid;             /* the tail is inside a partly sent line */

static volatile hci_con_handle_t s_con = HCI_CON_HANDLE_INVALID;
static bt_status_t s_st; /* counters; the bools and mtu change in the interrupt */

static uint8_t  s_prep[PREP_MAX];  /* BTstack context only */
static uint16_t s_prep_len;
static bool     s_prep_bad;

static btstack_packet_callback_registration_t s_hci_cb;
static btstack_context_callback_registration_t s_send_req;

static uint8_t s_adv[3 + 2 + sizeof s_st.name];
static uint8_t s_adv_len;
/* Scan response: the NUS service UUID, little-endian. */
static const uint8_t s_scan_rsp[] = {
    17, BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS,
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0, 0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E,
};

static void lock(void)   { async_context_acquire_lock_blocking(cyw43_arch_async_context()); }
static void unlock(void) { async_context_release_lock(cyw43_arch_async_context()); }

/* ---- TX: runs in the BTstack context (lock held) ------------------------ */

static void tx_reset(void)
{
    s_tx_head = s_tx_tail = 0;
    s_tx_pending = false;
    s_tx_mid = false;
}

static void can_send_now(void *ctx)
{
    (void)ctx;
    s_tx_pending = false;
    hci_con_handle_t con = s_con;
    if (con == HCI_CON_HANDLE_INVALID || !s_st.subscribed) {
        tx_reset();
        return;
    }
    uint32_t used = s_tx_head - s_tx_tail;
    if (used == 0) return;
    uint16_t mtu = att_server_get_mtu(con);
    uint32_t n = mtu > 3u ? mtu - 3u : 20u;
    if (n > used) n = used;
    /* Contiguous up to the end of the ring; the rest goes next time. */
    uint32_t off = s_tx_tail % TX_RING;
    if (n > TX_RING - off) n = TX_RING - off;
    if (att_server_notify(con, NUS_TX_HANDLE, &s_tx[off], (uint16_t)n) == ERROR_CODE_SUCCESS) {
        s_tx_tail += n;
        s_st.tx_bytes += n;
        s_tx_mid = s_tx[(s_tx_tail - 1u) % TX_RING] != '\n';
    }
    if (s_tx_head != s_tx_tail) {
        s_tx_pending = true;
        att_server_request_to_send_notification(&s_send_req, con);
    }
}

/* ---- events and RX: BTstack context ------------------------------------- */

/* RTCM bytes written to RX, into the ring for bt_poll(). */
static void rx_put(const uint8_t *data, uint16_t size)
{
    uint32_t head = s_rx_head;
    uint32_t room = RX_RING - (head - s_rx_tail);
    uint32_t n = size <= room ? size : room;
    for (uint32_t i = 0; i < n; i++) s_rx[(head + i) % RX_RING] = data[i];
    __dmb();
    s_rx_head = head + n;
    s_st.rx_bytes += size;
    s_st.rx_overflow += size - n;
    s_rx_last_us = time_us_64();
}

/* Our own NUS server instead of BTstack's nordic_spp_service_server, which
 * drops long writes: RX as a plain write, a write without response or a long
 * write, and the TX notifications switched by the client configuration. */
static int att_write(hci_con_handle_t con, uint16_t handle, uint16_t mode, uint16_t offset, uint8_t *buf,
                     uint16_t size)
{
    switch (mode) {
    case ATT_TRANSACTION_MODE_NONE:
        break;
    case ATT_TRANSACTION_MODE_ACTIVE: /* one part of a long write */
        if (handle != NUS_RX_HANDLE) return ATT_ERROR_WRITE_NOT_PERMITTED;
        if ((uint32_t)offset + size > PREP_MAX) {
            s_prep_bad = true;
            return ATT_ERROR_INVALID_OFFSET;
        }
        memcpy(&s_prep[offset], buf, size);
        if (offset + size > s_prep_len) s_prep_len = (uint16_t)(offset + size);
        return 0;
    case ATT_TRANSACTION_MODE_EXECUTE:
        if (!s_prep_bad && s_prep_len > 0) {
            rx_put(s_prep, s_prep_len);
            s_st.rx_long_writes++;
        }
        s_prep_len = 0;
        s_prep_bad = false;
        return 0;
    case ATT_TRANSACTION_MODE_CANCEL:
        s_prep_len = 0;
        s_prep_bad = false;
        return 0;
    default: /* VALIDATE */
        return 0;
    }
    if (handle == NUS_RX_HANDLE) {
        rx_put(buf, size);
    } else if (handle == NUS_TX_CCC && size >= 2) {
        bool on = little_endian_read_16(buf, 0) != 0;
        s_con = con;
        s_st.subscribed = on;
        tx_reset();
        printf("[bt] NMEA notifications %s\n", on ? "on" : "off");
    }
    return 0;
}

static void hci_handler(uint8_t type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    (void)channel;
    (void)size;
    if (type != HCI_EVENT_PACKET) return;
    switch (hci_event_packet_get_type(packet)) {
    case BTSTACK_EVENT_STATE:
        if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING) {
            bd_addr_t a;
            gap_local_bd_addr(a);
            printf("[bt] advertising as %s (%s)\n", s_st.name, bd_addr_to_str(a));
        }
        break;
    case ATT_EVENT_CONNECTED:
        s_con = att_event_connected_get_handle(packet);
        s_st.connected = true;
        s_st.mtu = att_server_get_mtu(s_con);
        s_st.connections++;
        printf("[bt] connected\n");
        break;
    case ATT_EVENT_MTU_EXCHANGE_COMPLETE:
        s_st.mtu = att_event_mtu_exchange_complete_get_MTU(packet);
        break;
    case ATT_EVENT_DISCONNECTED:
        s_con = HCI_CON_HANDLE_INVALID;
        s_st.connected = false;
        s_st.subscribed = false;
        s_st.mtu = 0;
        s_prep_len = 0;
        s_prep_bad = false;
        tx_reset();
        printf("[bt] disconnected\n");
        break;
    default:
        break;
    }
}

static uint16_t att_read(hci_con_handle_t con, uint16_t handle, uint16_t offset, uint8_t *buf, uint16_t size)
{
    (void)con;
    if (handle == ATT_CHARACTERISTIC_GAP_DEVICE_NAME_01_VALUE_HANDLE) {
        return att_read_callback_handle_blob((const uint8_t *)s_st.name, (uint16_t)strlen(s_st.name), offset, buf,
                                             size);
    }
    return 0;
}

/* ---- main loop ---------------------------------------------------------- */

bool bt_init(eth_rtcm_out_fn rtcm_out)
{
    s_rtcm_out = rtcm_out;
    rtcm_frame_init(&s_rtcm);

    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    snprintf(s_st.name, sizeof s_st.name, "OpenGINS-%02X%02X", id.id[PICO_UNIQUE_BOARD_ID_SIZE_BYTES - 2],
             id.id[PICO_UNIQUE_BOARD_ID_SIZE_BYTES - 1]);
    size_t nl = strlen(s_st.name);
    s_adv_len = 0;
    s_adv[s_adv_len++] = 2;
    s_adv[s_adv_len++] = BLUETOOTH_DATA_TYPE_FLAGS;
    s_adv[s_adv_len++] = 0x06; /* LE general discoverable, no BR/EDR */
    s_adv[s_adv_len++] = (uint8_t)(nl + 1);
    s_adv[s_adv_len++] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
    memcpy(&s_adv[s_adv_len], s_st.name, nl);
    s_adv_len = (uint8_t)(s_adv_len + nl);

    s_send_req.callback = can_send_now;

    lock();
    l2cap_init();
    sm_init();
    sm_set_io_capabilities(IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    sm_set_authentication_requirements(0); /* no bonding, no MITM */
    att_server_init(profile_data, att_read, att_write);

    s_hci_cb.callback = hci_handler;
    hci_add_event_handler(&s_hci_cb);
    att_server_register_packet_handler(hci_handler);

    bd_addr_t null_addr = { 0 };
    gap_advertisements_set_params(ADV_INTERVAL, ADV_INTERVAL, 0 /* ADV_IND */, 0, null_addr, 0x07, 0);
    gap_advertisements_set_data(s_adv_len, s_adv);
    gap_scan_response_set_data((uint8_t)sizeof s_scan_rsp, (uint8_t *)s_scan_rsp);
    gap_advertisements_enable(1);

    hci_power_control(HCI_POWER_ON);
    unlock();

    s_st.running = true;
    return true;
}

static void on_frame(void *ctx, const uint8_t *f, size_t len)
{
    (void)ctx;
    s_st.rtcm_last_type = rtcm_frame_msg_type(f, len);
    const eth_rtcm_result_t r = s_rtcm_out != NULL ? s_rtcm_out(f, len) : ETH_RTCM_NOT_SELECTED;
    if (r == ETH_RTCM_FORWARDED) {
        s_st.rtcm_forwarded++;
    } else if (r == ETH_RTCM_REFUSED) {
        s_st.rtcm_refused++;
    } else {
        s_st.rtcm_dropped++;
    }
}

bool bt_poll(uint64_t now)
{
    (void)now;
    if (!s_st.running) return false;
    uint32_t tail = s_rx_tail;
    uint32_t used = s_rx_head - tail;
    if (used == 0) return false;
    __dmb();
    if (used > RX_PER_POLL) used = RX_PER_POLL;
    while (used > 0) {
        uint32_t off = tail % RX_RING;
        uint32_t n = RX_RING - off < used ? RX_RING - off : used;
        rtcm_frame_push(&s_rtcm, &s_rx[off], n, on_frame, NULL);
        tail += n;
        used -= n;
    }
    s_rx_tail = tail;
    return true;
}

bool bt_subscribed(void)
{
    return s_st.running && s_st.subscribed;
}

/* The lines tx_trim() looks at, oldest first: static, not on core 0's small
 * stack; used only under the lock. Lines past these are kept. */
#define TRIM_LINES 128u
static uint32_t s_trim_at[TRIM_LINES];
static uint16_t s_trim_len[TRIM_LINES];
static bool     s_trim_drop[TRIM_LINES];

static bool tx_is_gga(uint32_t at)
{
    return s_tx[(at + 3u) % TX_RING] == 'G' && s_tx[(at + 4u) % TX_RING] == 'G' && s_tx[(at + 5u) % TX_RING] == 'A';
}

/* Moves n bytes from src up to dst (dst >= src, ring positions). */
static void tx_move_up(uint32_t dst, uint32_t src, uint32_t n)
{
    if (dst == src) return;
    for (uint32_t i = n; i-- > 0;) s_tx[(dst + i) % TX_RING] = s_tx[(src + i) % TX_RING];
}

/* Drops unsent lines until at most keep bytes wait, under the lock: the
 * oldest other lines first, a GGA (the position SW Maps shows) only when no
 * other is left, and the kept ones moved up together toward the head. A line
 * already partly sent stays whole. Lines end in '\n' (NMEA). */
static void tx_trim(uint32_t keep)
{
    uint32_t used = s_tx_head - s_tx_tail;
    if (used <= keep) return;
    uint32_t first = s_tx_tail; /* the first whole line */
    if (s_tx_mid) {
        while (first != s_tx_head && s_tx[first % TX_RING] != '\n') first++;
        if (first == s_tx_head) return;
        first++;
    }
    uint32_t n = 0, p = first;
    while (p != s_tx_head && n < TRIM_LINES) {
        uint32_t q = p;
        while (q != s_tx_head && s_tx[q % TX_RING] != '\n') q++;
        if (q == s_tx_head) break;
        s_trim_at[n] = p;
        s_trim_len[n] = (uint16_t)(q + 1u - p);
        s_trim_drop[n] = false;
        n++;
        p = q + 1u;
    }
    int32_t excess = (int32_t)(used - keep);
    for (int pass = 0; pass < 2 && excess > 0; pass++) {
        for (uint32_t i = 0; i < n && excess > 0; i++) {
            if (s_trim_drop[i] || (pass == 0 && tx_is_gga(s_trim_at[i]))) continue;
            s_trim_drop[i] = true;
            excess -= s_trim_len[i];
            s_st.tx_trimmed++;
        }
    }
    /* Everything from p on stays where it is; the kept lines go below it. */
    uint32_t w = p;
    for (uint32_t i = n; i-- > 0;) {
        if (s_trim_drop[i]) continue;
        w -= s_trim_len[i];
        tx_move_up(w, s_trim_at[i], s_trim_len[i]);
    }
    w -= first - s_tx_tail;
    tx_move_up(w, s_tx_tail, first - s_tx_tail);
    s_tx_tail = w;
}

/* Queues a line if the backlog stays at most limit bytes with it; trim first
 * drops the oldest lines to make room. */
static bool tx_put(const char *line, size_t len, uint32_t limit, bool low, bool skip, bool trim)
{
    if (!bt_subscribed()) return false;
    bool ok = false;
    lock();
    hci_con_handle_t con = s_con;
    if (s_st.subscribed && con != HCI_CON_HANDLE_INVALID) {
        if (trim && !skip && len <= limit) tx_trim(limit - (uint32_t)len);
        uint32_t used = s_tx_head - s_tx_tail;
        if (!skip && used <= limit && len <= limit - used) {
            for (size_t i = 0; i < len; i++) s_tx[(s_tx_head + i) % TX_RING] = (uint8_t)line[i];
            s_tx_head += (uint32_t)len;
            if (low) s_st.tx_low_lines++;
            else s_st.tx_lines++;
            ok = true;
            if (!s_tx_pending) {
                s_tx_pending = true;
                att_server_request_to_send_notification(&s_send_req, con);
            }
        } else if (low) {
            s_st.tx_low_dropped++;
        } else {
            s_st.tx_dropped++;
        }
    }
    unlock();
    return ok;
}

bool bt_send(const char *line, size_t len)
{
    return tx_put(line, len, BT_MAX_BACKLOG, false, false, true);
}

bool bt_send_low(const char *line, size_t len, bool skip)
{
    return tx_put(line, len, BT_LOW_MAX_BACKLOG, true, skip, false);
}

void bt_get_status(bt_status_t *st, uint64_t now)
{
    *st = s_st;
    st->rtcm_frames = s_rtcm.frames;
    st->rtcm_crc_errors = s_rtcm.crc_errors;
    uint64_t last = s_rx_last_us;
    if (last == 0) {
        st->rtcm_age_ms = -1;
    } else {
        uint64_t ms = now > last ? (now - last) / 1000u : 0u; /* a write after now was read */
        st->rtcm_age_ms = ms > INT32_MAX ? INT32_MAX : (int32_t)ms;
    }
}
