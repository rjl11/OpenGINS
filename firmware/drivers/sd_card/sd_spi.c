#include "sd_spi.h"

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "pico/time.h"

#define INIT_HZ        400000u
#define MAX_HZ         25000000u
#define CMD_BUSY_US    500000u  /* card busy before a command                */
#define TOKEN_US       100000u  /* read: data token after CMD17 / CMD9        */
#define WRITE_BUSY_US  500000u  /* blocking write: programming               */
#define STREAM_BUSY_US 1000000u /* stream: a block or the stop this long: failed */
#define ACMD41_US      1000000u

/* ---- bus ---------------------------------------------------------------- */

static uint8_t xfer(sd_spi_t *sd, uint8_t b)
{
    uint8_t r;
    spi_write_read_blocking(sd->spi, &b, &r, 1);
    return r;
}

static void cs_low(sd_spi_t *sd) { gpio_put(sd->cs_pin, 0); }

static void cs_high(sd_spi_t *sd)
{
    gpio_put(sd->cs_pin, 1);
    xfer(sd, 0xFF); /* the card releases DO on the next clock */
}

/* Waits (blocking) until DO idles high: the card is not busy. */
static bool wait_ready(sd_spi_t *sd, uint32_t timeout_us)
{
    uint64_t t0 = time_us_64();
    for (;;) {
        if (xfer(sd, 0xFF) == 0xFF) return true;
        if (time_us_64() - t0 > timeout_us) return false;
    }
}

/* A command with CS already low; returns R1 (0xFF: no answer). */
static uint8_t cmd(sd_spi_t *sd, uint8_t idx, uint32_t arg)
{
    if (idx != 0 && !wait_ready(sd, CMD_BUSY_US)) return 0xFF;
    uint8_t f[6] = { (uint8_t)(0x40u | idx), (uint8_t)(arg >> 24), (uint8_t)(arg >> 16), (uint8_t)(arg >> 8),
                     (uint8_t)arg, 0x01 };
    if (idx == 0) f[5] = 0x95;
    if (idx == 8) f[5] = 0x87;
    spi_write_blocking(sd->spi, f, 6);
    uint8_t r = 0xFF;
    for (int i = 0; i < 10; i++) {
        r = xfer(sd, 0xFF);
        if (!(r & 0x80)) break;
    }
    return r;
}

static uint8_t acmd(sd_spi_t *sd, uint8_t idx, uint32_t arg)
{
    uint8_t r = cmd(sd, 55, 0);
    if (r > 1) return r;
    return cmd(sd, idx, arg);
}

/* Waits for the start token 0xFE of a data block, then reads it. */
static bool read_data(sd_spi_t *sd, uint8_t *buf, uint32_t n)
{
    uint64_t t0 = time_us_64();
    uint8_t t;
    do {
        t = xfer(sd, 0xFF);
        if (t == 0xFE) break;
        if (t != 0xFF || time_us_64() - t0 > TOKEN_US) return false;
    } while (true);
    spi_read_blocking(sd->spi, 0xFF, buf, n);
    xfer(sd, 0xFF); /* CRC, not checked */
    xfer(sd, 0xFF);
    return true;
}

static uint32_t addr(const sd_spi_t *sd, uint32_t lba) { return sd->block_addr ? lba : lba * 512u; }

/* ---- set-up and probe --------------------------------------------------- */

bool sd_spi_init(sd_spi_t *sd, spi_inst_t *spi, unsigned sck, unsigned mosi, unsigned miso, unsigned cs,
                 uint32_t fast_hz)
{
    *sd = (sd_spi_t){ .spi = spi, .cs_pin = cs, .fast_hz = fast_hz > MAX_HZ ? MAX_HZ : fast_hz };
    sd->dma_tx = dma_claim_unused_channel(false);
    sd->dma_rx = dma_claim_unused_channel(false);
    if (sd->dma_tx < 0 || sd->dma_rx < 0) {
        if (sd->dma_tx >= 0) dma_channel_unclaim((unsigned)sd->dma_tx);
        if (sd->dma_rx >= 0) dma_channel_unclaim((unsigned)sd->dma_rx);
        return false;
    }
    sd->hz = spi_init(spi, INIT_HZ);
    spi_set_format(spi, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(sck, GPIO_FUNC_SPI);
    gpio_set_function(mosi, GPIO_FUNC_SPI);
    gpio_set_function(miso, GPIO_FUNC_SPI);
    gpio_pull_up(miso); /* DO floats with no card */
    gpio_init(cs);
    gpio_put(cs, 1);
    gpio_set_dir(cs, GPIO_OUT);
    return true;
}

void sd_spi_probe_reset(sd_spi_t *sd)
{
    sd->present = false;
    sd->probe_step = 0;
    sd->st = SD_STREAM_IDLE;
    gpio_put(sd->cs_pin, 1);
}

static void parse_csd(sd_spi_t *sd, const uint8_t *c)
{
    if ((c[0] >> 6) == 1) { /* CSD 2.0: SDHC / SDXC */
        uint32_t c_size = ((uint32_t)(c[7] & 0x3Fu) << 16) | ((uint32_t)c[8] << 8) | c[9];
        sd->sectors = (c_size + 1u) * 1024u;
    } else { /* CSD 1.0: SDSC */
        uint32_t bl_len = c[5] & 0x0Fu;
        uint32_t c_size = ((uint32_t)(c[6] & 3u) << 10) | ((uint32_t)c[7] << 2) | (c[8] >> 6);
        uint32_t mult = ((uint32_t)(c[9] & 3u) << 1) | (c[10] >> 7);
        uint32_t blocks = (c_size + 1u) << (mult + 2u);
        sd->sectors = bl_len >= 9u ? blocks << (bl_len - 9u) : blocks;
    }
}

int sd_spi_probe(sd_spi_t *sd, uint64_t now)
{
    static bool s_v2;
    static uint8_t s_cmd0_tries;
    uint8_t r, b[16];
    switch (sd->probe_step) {
    case 0: /* slow clock, 80 clocks with CS high */
        sd->present = false;
        sd->st = SD_STREAM_IDLE;
        sd->hz = spi_set_baudrate(sd->spi, INIT_HZ);
        gpio_put(sd->cs_pin, 1);
        for (int i = 0; i < 10; i++) xfer(sd, 0xFF);
        s_cmd0_tries = 0;
        sd->probe_step = 1;
        return SD_SPI_PENDING;
    case 1: /* CMD0: to the idle state, SPI mode */
        cs_low(sd);
        r = cmd(sd, 0, 0);
        cs_high(sd);
        if (r == 0x01) {
            sd->probe_step = 2;
            return SD_SPI_PENDING;
        }
        if (++s_cmd0_tries < 3) return SD_SPI_PENDING;
        sd->probe_step = 0;
        return SD_SPI_NO_CARD;
    case 2: /* CMD8: version 2 cards echo the pattern */
        cs_low(sd);
        r = cmd(sd, 8, 0x1AA);
        if (r == 0x01) {
            spi_read_blocking(sd->spi, 0xFF, b, 4);
            s_v2 = true;
            if (b[3] != 0xAA) r = 0xFF;
        } else if (r & 0x04) {
            s_v2 = false; /* illegal command: version 1 */
            r = 0x01;
        }
        cs_high(sd);
        if (r != 0x01) break;
        sd->probe_t0 = now;
        sd->probe_step = 3;
        return SD_SPI_PENDING;
    case 3: /* ACMD41 until the card leaves the idle state, one try per call */
        cs_low(sd);
        r = acmd(sd, 41, s_v2 ? 1u << 30 : 0u);
        cs_high(sd);
        if (r == 0x00) {
            sd->probe_step = 4;
            return SD_SPI_PENDING;
        }
        if (r == 0x01 && now - sd->probe_t0 < ACMD41_US) return SD_SPI_PENDING;
        break;
    case 4: /* CMD58: block or byte addresses */
        sd->block_addr = false;
        cs_low(sd);
        if (s_v2) {
            r = cmd(sd, 58, 0);
            if (r == 0x00) {
                spi_read_blocking(sd->spi, 0xFF, b, 4);
                sd->block_addr = (b[0] & 0x40u) != 0;
            }
        } else {
            r = 0x00;
        }
        if (r == 0x00 && !sd->block_addr) r = cmd(sd, 16, 512);
        cs_high(sd);
        if (r != 0x00) break;
        sd->probe_step = 5;
        return SD_SPI_PENDING;
    case 5: /* CMD9: the capacity, then the fast clock */
        cs_low(sd);
        r = cmd(sd, 9, 0);
        bool ok = r == 0x00 && read_data(sd, b, 16);
        cs_high(sd);
        if (!ok) break;
        parse_csd(sd, b);
        sd->hz = spi_set_baudrate(sd->spi, sd->fast_hz);
        sd->present = true;
        sd->probe_step = 6;
        return SD_SPI_OK;
    default:
        return sd->present ? SD_SPI_OK : SD_SPI_ERR_INIT;
    }
    sd->probe_step = 0;
    return SD_SPI_ERR_INIT;
}

/* ---- blocking sectors --------------------------------------------------- */

int sd_spi_read(sd_spi_t *sd, uint32_t lba, uint8_t *buf, uint32_t count)
{
    if (!sd->present || sd->st != SD_STREAM_IDLE) return SD_SPI_ERR_STATE;
    for (; count > 0; count--, lba++, buf += 512) {
        cs_low(sd);
        uint8_t r = cmd(sd, 17, addr(sd, lba));
        bool ok = r == 0x00 && read_data(sd, buf, 512);
        cs_high(sd);
        if (!ok) return r == 0xFF ? SD_SPI_ERR_TIMEOUT : SD_SPI_ERR_CMD;
    }
    return SD_SPI_OK;
}

int sd_spi_write(sd_spi_t *sd, uint32_t lba, const uint8_t *buf, uint32_t count)
{
    if (!sd->present || sd->st != SD_STREAM_IDLE) return SD_SPI_ERR_STATE;
    for (; count > 0; count--, lba++, buf += 512) {
        cs_low(sd);
        uint8_t r = cmd(sd, 24, addr(sd, lba));
        if (r != 0x00) {
            cs_high(sd);
            return r == 0xFF ? SD_SPI_ERR_TIMEOUT : SD_SPI_ERR_CMD;
        }
        xfer(sd, 0xFF);
        xfer(sd, 0xFE);
        spi_write_blocking(sd->spi, buf, 512);
        xfer(sd, 0xFF);
        xfer(sd, 0xFF);
        uint8_t resp = 0xFF;
        for (int i = 0; i < 8 && resp == 0xFF; i++) resp = xfer(sd, 0xFF);
        bool ok = (resp & 0x1Fu) == 0x05u && wait_ready(sd, WRITE_BUSY_US);
        cs_high(sd);
        if (!ok) return SD_SPI_ERR_WRITE;
    }
    return SD_SPI_OK;
}

int sd_spi_sync(sd_spi_t *sd)
{
    if (!sd->present || sd->st != SD_STREAM_IDLE) return SD_SPI_ERR_STATE;
    cs_low(sd);
    bool ok = wait_ready(sd, WRITE_BUSY_US);
    cs_high(sd);
    return ok ? SD_SPI_OK : SD_SPI_ERR_TIMEOUT;
}

/* ---- stream ------------------------------------------------------------- */

int sd_spi_stream_open(sd_spi_t *sd, uint32_t lba)
{
    if (!sd->present || sd->st != SD_STREAM_IDLE) return SD_SPI_ERR_STATE;
    cs_low(sd);
    uint8_t r = cmd(sd, 25, addr(sd, lba));
    if (r != 0x00) {
        cs_high(sd);
        return r == 0xFF ? SD_SPI_ERR_TIMEOUT : SD_SPI_ERR_CMD;
    }
    xfer(sd, 0xFF); /* Nwr before the first token */
    sd->st = SD_STREAM_READY; /* CS stays low while the stream is open */
    return SD_SPI_OK;
}

int sd_spi_stream_write(sd_spi_t *sd, const uint8_t *block)
{
    if (sd->st != SD_STREAM_READY) return SD_SPI_ERR_STATE;
    xfer(sd, 0xFC); /* multi-block data token */
    while (spi_is_readable(sd->spi)) (void)spi_get_hw(sd->spi)->dr;

    dma_channel_config rx = dma_channel_get_default_config((unsigned)sd->dma_rx);
    channel_config_set_transfer_data_size(&rx, DMA_SIZE_8);
    channel_config_set_read_increment(&rx, false);
    channel_config_set_write_increment(&rx, false);
    channel_config_set_dreq(&rx, spi_get_dreq(sd->spi, false));
    dma_channel_configure((unsigned)sd->dma_rx, &rx, &sd->dummy, &spi_get_hw(sd->spi)->dr, 512, false);

    dma_channel_config tx = dma_channel_get_default_config((unsigned)sd->dma_tx);
    channel_config_set_transfer_data_size(&tx, DMA_SIZE_8);
    channel_config_set_read_increment(&tx, true);
    channel_config_set_write_increment(&tx, false);
    channel_config_set_dreq(&tx, spi_get_dreq(sd->spi, true));
    dma_channel_configure((unsigned)sd->dma_tx, &tx, &spi_get_hw(sd->spi)->dr, block, 512, false);

    dma_start_channel_mask((1u << (unsigned)sd->dma_rx) | (1u << (unsigned)sd->dma_tx));
    sd->st = SD_STREAM_DMA;
    return SD_SPI_OK;
}

int sd_spi_stream_close(sd_spi_t *sd)
{
    if (sd->st != SD_STREAM_READY) return SD_SPI_ERR_STATE;
    xfer(sd, 0xFD); /* stop transmission token */
    xfer(sd, 0xFF); /* Nbr */
    sd->st = SD_STREAM_STOPPING;
    sd->st_since = time_us_64();
    return SD_SPI_OK;
}

void sd_spi_stream_abort(sd_spi_t *sd)
{
    dma_channel_abort((unsigned)sd->dma_tx);
    dma_channel_abort((unsigned)sd->dma_rx);
    while (spi_is_readable(sd->spi)) (void)spi_get_hw(sd->spi)->dr;
    cs_high(sd);
    sd->st = SD_STREAM_IDLE;
    sd->present = false;
    sd->probe_step = 0;
}

static void busy_done(sd_spi_t *sd, uint32_t us)
{
    sd->busy_last_us = us;
    if (us > sd->busy_max_us) sd->busy_max_us = us;
    unsigned k = us < 1000u ? 0 : us < 4000u ? 1 : us < 16000u ? 2 : us < 64000u ? 3 : us < 256000u ? 4 : 5;
    sd->busy_hist[k]++;
}

sd_stream_state_t sd_spi_stream_poll(sd_spi_t *sd, uint64_t now)
{
    uint8_t b;
    switch (sd->st) {
    case SD_STREAM_DMA:
        if (dma_channel_is_busy((unsigned)sd->dma_rx)) break;
        xfer(sd, 0xFF); /* CRC, ignored in SPI mode */
        xfer(sd, 0xFF);
        sd->resp_tries = 0;
        sd->st = SD_STREAM_RESP;
        /* fall through: the response usually comes in the next byte */
    case SD_STREAM_RESP:
        b = xfer(sd, 0xFF);
        if (b == 0xFF) {
            if (++sd->resp_tries > 16u) sd->st = SD_STREAM_FAILED;
            break;
        }
        if ((b & 0x1Fu) != 0x05u) {
            sd->st = SD_STREAM_FAILED;
            break;
        }
        sd->st = SD_STREAM_BUSY;
        sd->st_since = now;
        /* fall through */
    case SD_STREAM_BUSY:
        if (xfer(sd, 0xFF) == 0xFF) {
            busy_done(sd, (uint32_t)(time_us_64() - sd->st_since));
            sd->blocks++;
            sd->st = SD_STREAM_READY;
        } else if (now - sd->st_since > STREAM_BUSY_US) {
            busy_done(sd, (uint32_t)(now - sd->st_since));
            sd->st = SD_STREAM_FAILED;
        }
        break;
    case SD_STREAM_STOPPING:
        if (xfer(sd, 0xFF) == 0xFF) {
            cs_high(sd);
            sd->st = SD_STREAM_IDLE;
        } else if (now - sd->st_since > STREAM_BUSY_US) {
            sd->st = SD_STREAM_FAILED;
        }
        break;
    default:
        break;
    }
    return sd->st;
}

const char *sd_spi_strerror(int rc)
{
    switch (rc) {
    case SD_SPI_OK:          return "ok";
    case SD_SPI_PENDING:     return "pending";
    case SD_SPI_NO_CARD:     return "no card";
    case SD_SPI_ERR_INIT:    return "card set-up refused";
    case SD_SPI_ERR_TIMEOUT: return "card timeout";
    case SD_SPI_ERR_CMD:     return "command error";
    case SD_SPI_ERR_WRITE:   return "block not accepted";
    case SD_SPI_ERR_STATE:   return "wrong state";
    default:                 return "?";
    }
}
