/*
 * Codelab client: sends heartbeats to the watchdog, then goes silent (as if it hung).
 *
 *   ./pet [-n beats] [-i interval-ms]
 */
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/neutrino.h>
#include <unistd.h>

#include "codelab.h"

int main(int argc, char **argv)
{
    int beats = 20, interval_ms = 50;
    for (int c; (c = getopt(argc, argv, "n:i:")) != -1;) {
        if (c == 'n') beats = atoi(optarg);
        else if (c == 'i') interval_ms = atoi(optarg);
    }

    /* The file descriptor is a connection to the watchdog's channel... */
    int fd = open(WD_PATH, O_RDONLY);
    if (fd == -1) {
        perror(WD_PATH);
        return 1;
    }
    /* ...so we can MsgSend() our own message type on it. */
    beat_t beat = {MSG_BEAT, (uint16_t)getpid()};
    for (int i = 0; i < beats; i++) {
        if (MsgSend(fd, &beat, sizeof beat, NULL, 0) == -1) {
            perror("MsgSend");
            return 1;
        }
        usleep((useconds_t)interval_ms * 1000);
    }
    printf("pet: sent %d heartbeats, now going silent\n", beats);
    return 0;
}
