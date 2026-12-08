"""Lightweight 2D rescue-boat simulator with a stand-in AI captain.

The captain (the role SARA's mission control plays on the real boat) steers towards a person in
the water and sends thrust commands and telemetry to the supervisor over UDP. The boat only ever
moves with the thrust the supervisor sends back. Scenarios inject faults so the supervisor's
reaction can be seen and measured.

    python3 simulator/sim.py --scenario captain-freeze [--supervisor 127.0.0.1] [--view] [--log run.csv]
"""
import argparse
import csv
import math
import random
import socket
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import protocol as p  # noqa: E402

DT = 0.01            # physics step, s
CMD_PERIOD = 0.02    # captain command rate: 50 Hz
NAV_PERIOD = 0.05    # telemetry rate: 20 Hz
ESC_FAILSAFE = 0.10  # motor controllers cut thrust if the supervisor goes silent this long
SONAR_RANGE = 30.0
SONAR_HALF_ANGLE = math.radians(12)


@dataclass
class Boat:
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0
    speed: float = 0.0
    yaw_rate: float = 0.0

    def step(self, left: float, right: float, dt: float):
        # Two fixed thrusters: their sum drives surge, their difference drives yaw.
        surge = 1.6 * (left + right) - 0.35 * self.speed * abs(self.speed) - 0.2 * self.speed
        yaw = 1.2 * (left - right) * -1.0 - 1.5 * self.yaw_rate
        self.speed += surge * dt
        self.yaw_rate += yaw * dt
        self.heading = (self.heading + self.yaw_rate * dt + math.pi) % (2 * math.pi) - math.pi
        self.x += self.speed * math.cos(self.heading) * dt
        self.y += self.speed * math.sin(self.heading) * dt


@dataclass
class World:
    victim: tuple = (60.0, 30.0)
    obstacles: list = field(default_factory=list)  # (x, y, radius)

    def sonar(self, b: Boat) -> float:
        best = -1.0
        for ox, oy, r in self.obstacles:
            dx, dy = ox - b.x, oy - b.y
            d = math.hypot(dx, dy) - r
            if d > SONAR_RANGE:
                continue
            bearing = math.atan2(dy, dx) - b.heading
            bearing = (bearing + math.pi) % (2 * math.pi) - math.pi
            if abs(bearing) <= SONAR_HALF_ANGLE + math.atan2(r, max(d, 0.1)):
                d = max(d, 0.0)
                best = d if best < 0 else min(best, d)
        return best


class Captain:
    """Stand-in for SARA's mission control: PATROL -> APPROACH -> RESCUE."""

    def __init__(self, world: World):
        self.world = world
        self.phase = "APPROACH"

        self.avoid_until = -1.0

    def decide(self, b: Boat, t: float, supervisor_reasons):
        vx, vy = self.world.victim
        dist = math.hypot(vx - b.x, vy - b.y)
        if dist < 4.0:
            self.phase = "RESCUE"
            return 0.0, 0.0
        # The supervisor reports why it limited thrust; an obstacle ahead means replan: turn away.
        if "obstacle" in supervisor_reasons:
            self.avoid_until = t + 2.5
        if t < self.avoid_until:
            self.phase = "AVOID"
            if t < self.avoid_until - 1.5:
                return -0.4, 0.4  # turn in place, counter-clockwise
            return 0.6, 0.6       # then clear the obstacle on the new heading
        self.phase = "APPROACH"
        err = math.atan2(vy - b.y, vx - b.x) - b.heading
        err = (err + math.pi) % (2 * math.pi) - math.pi
        fwd = (0.8 if dist > 15 else 0.35) * max(0.0, math.cos(err))  # slow down to turn
        turn = max(-0.5, min(0.5, 1.2 * err))
        return fwd - turn, fwd + turn  # left > right turns clockwise


SCENARIOS = {
    "nominal": "The captain reaches the person in the water; no faults.",
    "captain-freeze": "At t=8 s the AI captain freezes while commanding 80% thrust.",
    "runaway": "At t=8 s a captain bug requests 150% thrust towards the open sea.",
    "obstacle": "A moored boat lies on the direct path; the captain does not see it.",
    "gps-loss": "GPS fix is lost from t=6 s to t=14 s.",
    "garbage": "From t=6 s the captain sends NaN and replayed commands among valid ones.",
}


def run(args):
    world = World()
    if args.scenario == "obstacle":
        world.obstacles.append((30.0, 15.0, 4.0))
    boat, captain = Boat(), Captain(world)
    random.seed(1)

    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("0.0.0.0", p.PORT_OUT))
    rx.setblocking(False)
    dest = (args.supervisor, p.PORT_IN)

    out = {"left": 0.0, "right": 0.0, "state": "?", "reasons": [], "jitter_max_ns": 0, "detect_ns": 0,
           "accepted": 0, "rejected": 0}
    out_at = -1.0
    # Sequence numbers start from the wall clock (ms) so they keep increasing when the captain
    # restarts; the supervisor rejects any number it has already seen as a replay.
    seq = (time.time_ns() // 1_000_000) & 0x7FFFFFFF
    t = 0.0
    next_cmd = next_nav = 0.0
    latched = (0.0, 0.0)  # what the motors would hold with no supervisor
    rows = []
    view = Viewer(world, args.scenario) if args.view else None
    start = time.monotonic()

    while t < args.duration:
        # Real time: the supervisor runs on real clocks, so the simulation must too.
        lag = start + t - time.monotonic()
        if lag > 0:
            time.sleep(lag)
        now_ns = time.monotonic_ns()

        try:
            while True:
                o = p.parse_output(rx.recv(128))
                if o and not args.direct:  # --direct: no supervisor, ignore one left running
                    out, out_at = o, t
        except BlockingIOError:
            pass

        if t >= next_cmd:
            next_cmd += CMD_PERIOD
            left, right = captain.decide(boat, t, out["reasons"])
            send = True
            if args.scenario == "captain-freeze" and t >= 8.0:
                send = False  # process hung: nothing more is sent
            if args.scenario == "runaway" and t >= 8.0:
                left = right = 1.5  # bug: beyond the motors' rating, away from the person
            if args.scenario == "garbage" and t >= 6.0 and random.random() < 0.3:
                bad = random.choice(["nan", "replay"])
                if bad == "nan":
                    tx.sendto(p.command(seq + 1, now_ns, float("nan"), 0.5), dest)
                else:
                    tx.sendto(p.command(max(seq - 5, 1), now_ns, 1.0, 1.0), dest)
            if send:
                seq += 1
                tx.sendto(p.command(seq, now_ns, left, right), dest)
                latched = (left, right)

        if t >= next_nav:
            next_nav += NAV_PERIOD
            fix = not (args.scenario == "gps-loss" and 6.0 <= t < 14.0)
            seq += 1
            tx.sendto(p.telemetry(seq, now_ns, boat.x, boat.y, boat.heading, boat.speed,
                                  world.sonar(boat), fix), dest)

        # Motor controllers apply only what the supervisor allowed, and fail safe if it is silent.
        if args.direct:
            ml, mr = (max(-1.5, min(1.5, v)) for v in latched)  # no safety layer: last command holds
        elif out_at >= 0 and t - out_at <= ESC_FAILSAFE:
            ml, mr = out["left"], out["right"]
        else:
            ml = mr = 0.0
        boat.step(ml, mr, DT)

        rows.append({"t": round(t, 3), "x": boat.x, "y": boat.y, "heading": boat.heading,
                     "speed": boat.speed, "left": ml, "right": mr, "state": out["state"],
                     "reasons": "|".join(out["reasons"]), "phase": captain.phase,
                     "sonar": world.sonar(boat),
                     "sup_age": round(t - out_at, 3) if out_at >= 0 else -1})  # since the supervisor last spoke
        if view and int(t / DT) % 10 == 0:  # 10 Hz redraw keeps the loop real-time
            view.draw(boat, out, captain, t, args.scenario)
        t += DT

    if args.log:
        with open(args.log, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    collisions = [r for r in rows if 0 <= r["sonar"] < 0.3]
    print(f"scenario={args.scenario} final_state={out['state']} accepted={out['accepted']} "
          f"rejected={out['rejected']} detect_us={out['detect_ns'] / 1000:.0f} "
          f"jitter_max_us={out['jitter_max_ns'] / 1000:.0f} phase={captain.phase} "
          f"dist_to_victim={math.hypot(world.victim[0] - boat.x, world.victim[1] - boat.y):.1f}m "
          f"max_range={max(math.hypot(r['x'], r['y']) for r in rows):.1f}m collisions={len(collisions)}")
    return rows


class Viewer:
    """Live 2D view in a separate process: drawing takes ~100+ ms, which must never stall the
    real-time loop (a stalled captain would trip the supervisor's 150 ms deadline)."""

    def __init__(self, world, scenario):
        import multiprocessing as mp
        child, self.conn = mp.Pipe(duplex=False)  # (receiving end, sending end)
        self.proc = mp.Process(target=_viewer_main, args=(child, world, scenario), daemon=True)
        self.proc.start()

    def draw(self, b, out, captain, t, scenario):
        self.conn.send((t, b.x, b.y, b.heading, b.speed, out["state"], out["reasons"], out["left"],
                        out["right"], captain.phase))


def _viewer_main(conn, world, scenario):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon
    fig, ax = plt.subplots(figsize=(9.4, 9.6))
    fig.canvas.manager.set_window_title("simulator: boat + AI captain")
    ax.set_aspect("equal")
    ax.set_xlim(-10, 75)
    ax.set_ylim(-25, 55)
    ax.add_patch(Circle((0, 0), 150, fill=False, ls="--", color="grey"))
    ax.plot(*world.victim, "o", color="tab:orange", ms=12)
    for ox, oy, r in world.obstacles:
        ax.add_patch(Circle((ox, oy), r, color="tab:brown"))
    trail, = ax.plot([], [], color="tab:blue", lw=1.5)
    boat = ax.add_patch(Polygon([[0, 0], [0, 0], [0, 0]], color="navy"))
    title = ax.set_title("")
    xs, ys = [], []
    plt.show(block=False)
    while True:
        msg = None
        while conn.poll():
            try:
                msg = conn.recv()
            except EOFError:
                return
        if msg:
            t, x, y, h, v, state, reasons, left, right, phase = msg
            xs.append(x)
            ys.append(y)
            trail.set_data(xs, ys)
            c, s_ = math.cos(h), math.sin(h)
            boat.set_xy([[x + 3 * c, y + 3 * s_], [x - 2 * c - 1.5 * s_, y - 2 * s_ + 1.5 * c],
                         [x - 2 * c + 1.5 * s_, y - 2 * s_ - 1.5 * c]])
            title.set_text(f"{scenario}  t={t:5.1f}s  supervisor={state}  {','.join(reasons)}\n"
                           f"captain={phase}  thrust L={left:+.2f} R={right:+.2f}  {v:.1f} m/s")
        plt.pause(0.05)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", choices=SCENARIOS, default="nominal")
    ap.add_argument("--supervisor", default="127.0.0.1", help="address of the supervisor (QNX target)")
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--direct", action="store_true",
                    help="baseline without supervisor: captain commands drive the motors directly")
    ap.add_argument("--view", action="store_true", help="live 2D view (matplotlib)")
    ap.add_argument("--log", help="write a CSV of the run")
    run(ap.parse_args())
