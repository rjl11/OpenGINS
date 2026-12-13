/* lwIP options of the coprocessor: the main firmware's
 * (app/lwipopts.h) plus httpd's delayed reads, with which a POST waits for
 * the main unit's reply over the link (app/web/web_coproc.h). */
#ifndef COPROC_LWIPOPTS_H
#define COPROC_LWIPOPTS_H

#include "../app/lwipopts.h"

#define LWIP_HTTPD_FS_ASYNC_READ 1

#endif
