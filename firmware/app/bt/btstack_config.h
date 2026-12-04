/*
 * BTstack configuration for the Bluetooth LE link to SW Maps (bt_nus.c,
 * plans/rtcm-over-bluetooth.md): one LE peripheral connection carrying the
 * Nordic UART Service, no Classic, no GATT client. Sizes follow the Pico SDK
 * examples' BLE configuration (pico-examples, pico_w/bt/config).
 */
#ifndef BTSTACK_CONFIG_H
#define BTSTACK_CONFIG_H

#ifndef ENABLE_BLE
#error "link pico_btstack_ble"
#endif

#define ENABLE_LE_PERIPHERAL
#define ENABLE_LE_DATA_LENGTH_EXTENSION
/* Errors only: BTstack's log goes to printf, i.e. the USB status text. */
#define ENABLE_LOG_ERROR
/* Required by the SDK's hci_dump_embedded_stdout.c, which is always built. */
#define ENABLE_PRINTF_HEXDUMP

#define MAX_NR_GATT_CLIENTS 0

/* Buffers: an ACL payload of 255 + 4 gives an ATT MTU up to 247, so one
 * NMEA sentence fits one notification. */
#define HCI_OUTGOING_PRE_BUFFER_SIZE 4
#define HCI_ACL_PAYLOAD_SIZE         (255 + 4)
#define HCI_ACL_CHUNK_SIZE_ALIGNMENT 4
#define MAX_NR_HCI_CONNECTIONS       1
#define MAX_NR_SM_LOOKUP_ENTRIES     3
#define MAX_NR_WHITELIST_ENTRIES     4
#define MAX_NR_LE_DEVICE_DB_ENTRIES  4

/* Few controller buffers and host flow control, so the CYW43's shared bus
 * is not overrun (as in the SDK examples). */
#define MAX_NR_CONTROLLER_ACL_BUFFERS 3
#define MAX_NR_CONTROLLER_SCO_PACKETS 3
#define ENABLE_HCI_CONTROLLER_TO_HOST_FLOW_CONTROL
#define HCI_HOST_ACL_PACKET_LEN (255 + 4)
#define HCI_HOST_ACL_PACKET_NUM 3
#define HCI_HOST_SCO_PACKET_LEN 120
#define HCI_HOST_SCO_PACKET_NUM 3

/* The LE device DB in the TLV flash bank (two sectors, moved below the
 * firmware's own flash records in CMakeLists.txt). No bonding is asked for,
 * so it is normally left unwritten. */
#define NVM_NUM_DEVICE_DB_ENTRIES 4
#define NVM_NUM_LINK_KEYS         4

/* No malloc for BTstack: a fixed ATT DB. */
#define MAX_ATT_DB_SIZE 512

#define HAVE_EMBEDDED_TIME_MS
#define HAVE_ASSERT
#define HCI_RESET_RESEND_TIMEOUT_MS 1000
#define ENABLE_SOFTWARE_AES128

#endif
