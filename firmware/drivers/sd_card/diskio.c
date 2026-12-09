/*
 * FatFs's disk interface (external/fatfs/diskio.h) over sd_spi, one drive.
 * Blocking; called only while no stream is open (sd_log.c).
 */
#include "ff.h"
#include "diskio.h"

#include "sd_card.h"

static sd_spi_t *s_sd;
static sd_card_time_fn s_time;

void sd_card_attach(sd_spi_t *sd, sd_card_time_fn fattime)
{
    s_sd = sd;
    s_time = fattime;
}

DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv != 0 || s_sd == NULL) return STA_NOINIT;
    return s_sd->present ? 0 : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    /* The card is set up by sd_spi_probe() before f_mount. */
    return disk_status(pdrv);
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
    if (disk_status(pdrv)) return RES_NOTRDY;
    return sd_spi_read(s_sd, (uint32_t)sector, buff, count) == SD_SPI_OK ? RES_OK : RES_ERROR;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
    if (disk_status(pdrv)) return RES_NOTRDY;
    return sd_spi_write(s_sd, (uint32_t)sector, buff, count) == SD_SPI_OK ? RES_OK : RES_ERROR;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if (disk_status(pdrv)) return RES_NOTRDY;
    switch (cmd) {
    case CTRL_SYNC:
        return sd_spi_sync(s_sd) == SD_SPI_OK ? RES_OK : RES_ERROR;
    case GET_SECTOR_COUNT:
        *(LBA_t *)buff = s_sd->sectors;
        return RES_OK;
    case GET_BLOCK_SIZE:
        *(DWORD *)buff = 1;
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

DWORD get_fattime(void)
{
    if (s_time != NULL) {
        uint32_t t = s_time();
        if (t != 0) return t;
    }
    /* No time yet: the fixed date of ffconf.h. */
    return ((DWORD)(FF_NORTC_YEAR - 1980) << 25) | ((DWORD)FF_NORTC_MON << 21) | ((DWORD)FF_NORTC_MDAY << 16);
}
