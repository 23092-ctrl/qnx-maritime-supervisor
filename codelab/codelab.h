/* Shared between the codelab watchdog and its client. */
#ifndef CODELAB_H
#define CODELAB_H

#include <stdint.h>
#include <sys/iomsg.h>

#define WD_PATH "/dev/codelab-wd"
#define MSG_BEAT (_IO_MAX + 1) /* above the resource-manager I/O message range */

typedef struct {
    uint16_t type; /* MSG_BEAT */
    uint16_t id;   /* which client */
} beat_t;

#endif
