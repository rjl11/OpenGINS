/*
 * The SD card driver library: sd_spi.h (the card in SPI mode) and FatFs
 * (external/fatfs, R0.15a, configured in ffconf.h: exFAT and FAT32, long
 * names, f_expand) on top of it through diskio.c.
 */
#ifndef SD_CARD_H
#define SD_CARD_H

#include <stdint.h>

#include "sd_spi.h"

/* FAT time (FatFs's get_fattime() layout) for new files, 0 if unknown. */
typedef uint32_t (*sd_card_time_fn)(void);

/* The card FatFs's drive 0 uses, and where file times come from. */
void sd_card_attach(sd_spi_t *sd, sd_card_time_fn fattime);

#endif /* SD_CARD_H */
