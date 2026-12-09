/*
 * microSD card in SPI mode (plans/sd-card-logging.md, "Writing").
 *
 * Two ways in:
 * - Blocking single-sector read / write (sd_spi_read() / sd_spi_write()),
 *   for FatFs (diskio.c): used only at mount, file open, reservation and
 *   delete, never per record.
 * - A non-blocking stream: one open CMD25 multi-block write. Each 512-byte
 *   block goes out by DMA (SPI TX, plus an RX channel into a dummy byte);
 *   the card's data response and its busy (DO low) are then polled by
 *   sd_spi_stream_poll() from the main loop, one byte per call, so nothing
 *   here waits for the card. No other command while a stream is open.
 *
 * The card is found and set up by sd_spi_probe(), a step per call (CMD0,
 * CMD8, ACMD41 until ready up to 1 s, CMD58, CMD9), so a card coming out of
 * reset never blocks core 0 either. SDHC / SDXC (block addresses) and SDSC
 * (byte addresses, CMD16 512) both work; SDUC has no SPI mode.
 *
 * Core 0 only, not thread safe, no interrupt. Error codes below -100.
 */
#ifndef SD_SPI_H
#define SD_SPI_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/spi.h"

#define SD_SPI_OK          0
#define SD_SPI_PENDING     1     /* probe: call again                       */
#define SD_SPI_NO_CARD     -101  /* no answer to CMD0                       */
#define SD_SPI_ERR_INIT    -102  /* CMD8 / ACMD41 / CMD58 / CMD9 refused    */
#define SD_SPI_ERR_TIMEOUT -103  /* card busy or no data token in time      */
#define SD_SPI_ERR_CMD     -104  /* a command answered with an error        */
#define SD_SPI_ERR_WRITE   -105  /* a data block was not accepted           */
#define SD_SPI_ERR_STATE   -106  /* call not allowed in this state          */

typedef enum {
    SD_STREAM_IDLE = 0,  /* no stream                                       */
    SD_STREAM_READY,     /* open, the next block may go                     */
    SD_STREAM_DMA,       /* a block is going out                            */
    SD_STREAM_RESP,      /* waiting for the data response                   */
    SD_STREAM_BUSY,      /* the card is programming the block               */
    SD_STREAM_STOPPING,  /* stop token sent, the card is busy               */
    SD_STREAM_FAILED,    /* a block was refused or the card stayed busy     */
} sd_stream_state_t;

typedef struct {
    spi_inst_t *spi;
    unsigned    cs_pin;
    uint32_t    fast_hz;      /* clock after the probe                       */
    uint32_t    hz;           /* the clock now (spi_set_baudrate's)          */
    int         dma_tx, dma_rx;

    /* card, after a probe */
    bool        present;
    bool        block_addr;   /* SDHC / SDXC                                 */
    uint32_t    sectors;      /* capacity in 512-byte sectors (CSD)          */
    uint8_t     probe_step;
    uint64_t    probe_t0;

    /* stream */
    sd_stream_state_t st;
    uint64_t    st_since;     /* when the current wait started               */
    uint32_t    resp_tries;
    uint32_t    blocks;       /* blocks written by streams since the probe   */
    uint32_t    busy_max_us;  /* longest card busy after a block             */
    uint32_t    busy_last_us;
    uint32_t    busy_hist[6]; /* busy < 1, < 4, < 16, < 64, < 256 ms, more    */
    uint8_t     dummy;
} sd_spi_t;

/* Pins, a free SPI and two DMA channels (false: none free). The bus runs at
 * 400 kHz until a probe succeeds, then at fast_hz (25 MHz at most). */
bool sd_spi_init(sd_spi_t *sd, spi_inst_t *spi, unsigned sck, unsigned mosi, unsigned miso, unsigned cs,
                 uint32_t fast_hz);

/* One step of finding and setting up a card. SD_SPI_PENDING until done;
 * SD_SPI_OK when the card is ready; an error (the card is then not present;
 * start again with sd_spi_probe_reset()). Each step takes well under 1 ms. */
int sd_spi_probe(sd_spi_t *sd, uint64_t now);
void sd_spi_probe_reset(sd_spi_t *sd);

/* Blocking sector access (stream closed). */
int sd_spi_read(sd_spi_t *sd, uint32_t lba, uint8_t *buf, uint32_t count);
int sd_spi_write(sd_spi_t *sd, uint32_t lba, const uint8_t *buf, uint32_t count);
/* Waits until the card is not busy (the end of FatFs's writes). */
int sd_spi_sync(sd_spi_t *sd);

/* Stream: open at lba (blocking for one command), send a 512-byte block
 * when the state is READY (buf must stay unchanged until it is READY
 * again), close (non-blocking: STOPPING until the card is done, then IDLE).
 * Poll on every main-loop pass while not IDLE. */
int sd_spi_stream_open(sd_spi_t *sd, uint32_t lba);
int sd_spi_stream_write(sd_spi_t *sd, const uint8_t *block);
int sd_spi_stream_close(sd_spi_t *sd);
sd_stream_state_t sd_spi_stream_poll(sd_spi_t *sd, uint64_t now);
/* Drops a failed stream (CS up, state IDLE); the card needs a new probe. */
void sd_spi_stream_abort(sd_spi_t *sd);

const char *sd_spi_strerror(int rc);

#endif /* SD_SPI_H */
