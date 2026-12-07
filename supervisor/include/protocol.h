/*
 * Wire protocol between the AI captain (Linux) and the supervisor (QNX).
 *
 * UDP, one datagram per message, little-endian, fixed size, no allocation and no parsing
 * beyond a size and magic check. The Python side mirrors these layouts with `struct`
 * (simulator/protocol.py); keep both in sync.
 *
 *   captain -> supervisor   port 47100   CommandMsg, TelemetryMsg
 *   supervisor -> captain   port 47101   OutputMsg (once per control tick)
 */
#ifndef QMS_PROTOCOL_H
#define QMS_PROTOCOL_H

#include <stdint.h>

#define QMS_MAGIC 0x31534d51u /* "QMS1" */
#define QMS_PORT_IN 47100
#define QMS_PORT_OUT 47101

enum qms_type {
    QMS_COMMAND = 1,   /* the captain's requested thrust */
    QMS_TELEMETRY = 2, /* navigation and sonar readings */
    QMS_OUTPUT = 3,    /* what the supervisor actually applies */
};

#pragma pack(push, 1)

typedef struct {
    uint32_t magic;
    uint8_t type;
    uint8_t pad[3];
    uint32_t seq;      /* strictly increasing per stream */
    uint64_t sent_ns;  /* sender's monotonic clock, echoed for round-trip timing */
} QmsHeader;

typedef struct {
    QmsHeader h;
    float left;   /* requested thrust, -1 (full astern) .. 1 (full ahead) */
    float right;
} QmsCommand;

typedef struct {
    QmsHeader h;
    float x, y;          /* metres, local frame */
    float heading;       /* radians */
    float speed;         /* m/s over ground */
    float sonar_range;   /* metres to the nearest obstacle ahead, < 0 if no echo */
    uint8_t gps_fix;     /* 0 = no fix */
    uint8_t pad[3];
} QmsTelemetry;

typedef struct {
    QmsHeader h;
    float left, right;      /* thrust applied to the motors */
    uint8_t state;          /* enum sv_state */
    uint8_t pad[3];
    uint32_t reasons;       /* bit set of enum sv_reason active this tick */
    uint32_t cmd_seq;       /* last command accepted */
    uint64_t cmd_sent_ns;   /* its sent_ns, for round-trip timing */
    uint32_t accepted, rejected;
    uint32_t tick_jitter_max_ns; /* worst lateness of the control tick so far */
    uint32_t detect_latency_ns;  /* last deadline miss: expiry -> safe output */
} QmsOutput;

#pragma pack(pop)

#endif
