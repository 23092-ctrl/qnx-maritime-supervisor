# Build the codelab programs for QNX 8.0 x86_64. Source the SDP environment first (in bash):
#   source ~/qnx800/qnxsdp-env.sh && make
CC = qcc -Vgcc_ntox86_64
CFLAGS = -Wall -Wextra -O2

all: 01_tick 02_watchdog pet solutions/03_watchdog_plus

01_tick: 01_tick.c
	$(CC) $(CFLAGS) -o $@ $<

02_watchdog: 02_watchdog.c codelab.h
	$(CC) $(CFLAGS) -o $@ $<

pet: pet.c codelab.h
	$(CC) $(CFLAGS) -o $@ $<

solutions/03_watchdog_plus: solutions/03_watchdog_plus.c codelab.h
	$(CC) $(CFLAGS) -o $@ $<

clean:
	rm -f 01_tick 02_watchdog pet solutions/03_watchdog_plus
