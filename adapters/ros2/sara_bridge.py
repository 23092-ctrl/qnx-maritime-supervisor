"""ROS 2 bridge between SARA (or any twin-thruster boat) and the QNX supervisor.

SARA's thruster mixer normally publishes thrust (N) straight to the motor topics. Remap its
outputs to the request topics below; this node forwards them to the supervisor and publishes
only the thrust the supervisor applies to the real motor topics.

    ros2 run sara_control thruster_mixer --ros-args \\
        -p left_topic:=/sara/thrust_request/left -p right_topic:=/sara/thrust_request/right
    python3 sara_bridge.py --ros-args -p supervisor:=127.0.0.1

If the mixer (or anything upstream: vision, mission, controller) stops publishing, the bridge
stops forwarding requests and the supervisor brings the boat to a safe stop.
Needs ROS 2 (tested with Humble) and the protocol module from ../../simulator.
"""
import math
import socket
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, String

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "simulator"))
import protocol as p  # noqa: E402


class SaraBridge(Node):
    def __init__(self):
        super().__init__("qnx_supervisor_bridge")
        self.supervisor = self.declare_parameter("supervisor", "127.0.0.1").value
        self.max_fwd = self.declare_parameter("max_thrust", 250.0).value   # N, as the mixer
        self.max_rev = -self.declare_parameter("min_thrust", -150.0).value
        self.request_timeout = self.declare_parameter("request_timeout_s", 0.1).value
        self.sonar_half_angle = math.radians(self.declare_parameter("sonar_half_angle_deg", 12.0).value)
        req_l = self.declare_parameter("request_left", "/sara/thrust_request/left").value
        req_r = self.declare_parameter("request_right", "/sara/thrust_request/right").value
        out_l = self.declare_parameter("left_topic", "/model/sara/joint/prop_left_joint/cmd_thrust").value
        out_r = self.declare_parameter("right_topic", "/model/sara/joint/prop_right_joint/cmd_thrust").value

        self.req = {"left": (0.0, -1.0), "right": (0.0, -1.0)}  # (newtons, receive time)
        self.odom = None
        self.sonar = -1.0
        self.seq = (time.time_ns() // 1_000_000) & 0x7FFFFFFF
        self.last_state = None
        self.last_output = time.monotonic()

        self.create_subscription(Float64, req_l, lambda m: self._request("left", m), 10)
        self.create_subscription(Float64, req_r, lambda m: self._request("right", m), 10)
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.create_subscription(LaserScan, "/sara/sonar_data", self._scan, 10)
        self.pub_l = self.create_publisher(Float64, out_l, 10)
        self.pub_r = self.create_publisher(Float64, out_r, 10)
        self.pub_state = self.create_publisher(String, "/sara/supervisor_state", 10)

        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("0.0.0.0", p.PORT_OUT))
        self.rx.setblocking(False)
        self.create_timer(0.02, self._send_command)   # 50 Hz
        self.create_timer(0.05, self._send_telemetry)  # 20 Hz
        self.create_timer(0.005, self._receive)
        self.create_timer(0.05, self._failsafe)
        self.get_logger().info(f"bridging {req_l}, {req_r} -> supervisor {self.supervisor} -> {out_l}, {out_r}")

    def _request(self, side, msg):
        self.req[side] = (msg.data, time.monotonic())

    def _odom(self, msg):
        self.odom = msg

    def _scan(self, msg):
        best = -1.0
        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if abs(angle) <= self.sonar_half_angle and msg.range_min <= r <= msg.range_max:
                best = r if best < 0 else min(best, r)
        self.sonar = best

    def _norm(self, newtons):
        return newtons / self.max_fwd if newtons >= 0 else newtons / self.max_rev

    def _denorm(self, thrust):
        return thrust * self.max_fwd if thrust >= 0 else thrust * self.max_rev

    def _send_command(self):
        now = time.monotonic()
        if any(now - t > self.request_timeout for _, t in self.req.values()):
            return  # upstream silent: send nothing, the supervisor's deadline does the rest
        self.seq += 1
        self.tx.sendto(p.command(self.seq, time.monotonic_ns(), self._norm(self.req["left"][0]),
                                 self._norm(self.req["right"][0])), (self.supervisor, p.PORT_IN))

    def _send_telemetry(self):
        if self.odom is None:
            return
        pose, twist = self.odom.pose.pose, self.odom.twist.twist
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.seq += 1
        # No GPS in SARA's simulation: odometry stands in for a fix.
        self.tx.sendto(p.telemetry(self.seq, time.monotonic_ns(), pose.position.x, pose.position.y, yaw,
                                   math.hypot(twist.linear.x, twist.linear.y), self.sonar, True),
                       (self.supervisor, p.PORT_IN))

    def _receive(self):
        try:
            while True:
                o = p.parse_output(self.rx.recv(128))
                if not o:
                    continue
                self.last_output = time.monotonic()
                self.pub_l.publish(Float64(data=self._denorm(o["left"])))
                self.pub_r.publish(Float64(data=self._denorm(o["right"])))
                state = f"{o['state']} {','.join(o['reasons']) or '-'}"
                if state != self.last_state:
                    self.pub_state.publish(String(data=state))
                    self.get_logger().info(f"supervisor: {state}")
                    self.last_state = state
        except BlockingIOError:
            pass


    def _failsafe(self):
        # The motors hold their last command; if the supervisor goes silent, zero them.
        if time.monotonic() - self.last_output > 0.1:
            self.pub_l.publish(Float64(data=0.0))
            self.pub_r.publish(Float64(data=0.0))
            if self.last_state != "SUPERVISOR-SILENT":
                self.get_logger().warn("supervisor silent: motors zeroed")
                self.last_state = "SUPERVISOR-SILENT"


def main():
    rclpy.init()
    rclpy.spin(SaraBridge())


if __name__ == "__main__":
    main()
