"""Python mirror of supervisor/include/protocol.h. Keep both in sync."""
import struct

MAGIC = 0x31534D51  # "QMS1"
PORT_IN, PORT_OUT = 47100, 47101
COMMAND, TELEMETRY, OUTPUT = 1, 2, 3

HEADER = "<IB3xIQ"
COMMAND_FMT = HEADER + "ff"
TELEMETRY_FMT = HEADER + "fffffB3x"
OUTPUT_FMT = HEADER + "ffB3xIIQIIII"

STATES = ["DISARMED", "ARMED", "DEGRADED", "SAFE_STOP", "ESTOP"]
REASONS = ["captain-lost", "nav-stale", "no-gps-fix", "obstacle", "overspeed", "geofence",
           "clamped", "slew", "estop", "disarmed"]

assert struct.calcsize(COMMAND_FMT) == 28
assert struct.calcsize(TELEMETRY_FMT) == 44
assert struct.calcsize(OUTPUT_FMT) == 64


def command(seq, sent_ns, left, right):
    return struct.pack(COMMAND_FMT, MAGIC, COMMAND, seq, sent_ns, left, right)


def telemetry(seq, sent_ns, x, y, heading, speed, sonar_range, gps_fix=True):
    return struct.pack(TELEMETRY_FMT, MAGIC, TELEMETRY, seq, sent_ns, x, y, heading, speed,
                       sonar_range, 1 if gps_fix else 0)


def parse_output(data):
    if len(data) != struct.calcsize(OUTPUT_FMT):
        return None
    (magic, typ, seq, sent_ns, left, right, state, reasons, cmd_seq, cmd_sent_ns, accepted,
     rejected, jitter_max_ns, detect_ns) = struct.unpack(OUTPUT_FMT, data)
    if magic != MAGIC or typ != OUTPUT:
        return None
    return {
        "seq": seq, "sent_ns": sent_ns, "left": left, "right": right,
        "state": STATES[state] if state < len(STATES) else "?",
        "reasons": [n for i, n in enumerate(REASONS) if reasons & (1 << i)],
        "cmd_seq": cmd_seq, "cmd_sent_ns": cmd_sent_ns, "accepted": accepted,
        "rejected": rejected, "jitter_max_ns": jitter_max_ns, "detect_ns": detect_ns,
    }
