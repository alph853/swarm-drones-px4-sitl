from __future__ import annotations

from enum import Enum
from functools import partial

import rclpy
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from uavcons_interfaces.msg import SwarmMembers

from .algorithms import ReynoidsAlgorithm, ReynoidsConfig


class AgentState(str, Enum):
    WAIT_GOAL = "WAIT_GOAL"
    TAKEOFF = "TAKEOFF"
    MISSION = "MISSION"


class SwarmAgent(Node):
    """
    High-level swarm agent (per drone):
    - Waits for `swarm/goal` to exist before doing anything (relative; use namespaces/remaps in launch).
    - Performs a simple vertical takeoff to `takeoff_alt` using velocity setpoints.
    - After takeoff, runs the selected swarm algorithm (currently: Reynoids).

    Publishes: `target/twist` (in the vehicle namespace)
    Subscribes: `odometry`, `swarm/goal`, `swarm/members` (relative; use namespaces/remaps in launch)
    """

    def __init__(self) -> None:
        super().__init__("swarm_agent")

        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("algorithm", "reynoids")

        self.declare_parameter("takeoff_alt", 2.0)
        self.declare_parameter("takeoff_reached_tol", 0.1)
        self.declare_parameter("takeoff_hold_s", 1.0)

        # Reynoids params (forwarded to algorithm config)
        self.declare_parameter("r_neighbor", 6.0)
        self.declare_parameter("neighbor_timeout_s", 0.5)
        self.declare_parameter("min_sep", 1.5)
        self.declare_parameter("k_sep", 2.0)
        self.declare_parameter("k_align", 0.6)
        self.declare_parameter("k_coh", 0.4)
        self.declare_parameter("k_goal", 0.8)
        self.declare_parameter("v_max", 4.0)
        self.declare_parameter("use_3d", False)
        self.declare_parameter("k_alt", 1.0)

        self._rate_hz = float(self.get_parameter("rate_hz").value)

        goal_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        members_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._self_odom: Odometry | None = None
        self._goal: PoseStamped | None = None
        self._neighbors_by_topic: dict[str, tuple[Odometry, int]] = {}
        self._neighbor_subs = []
        self._current_neighbor_topics: list[str] = []

        self._state: AgentState = AgentState.WAIT_GOAL
        self._takeoff_reached_s: float = 0.0

        self.create_subscription(Odometry, "odometry", self._on_self_odom, 10)
        self.create_subscription(PoseStamped, "swarm/goal", self._on_goal, goal_qos)
        self.create_subscription(
            SwarmMembers, "swarm/members", self._on_members, members_qos
        )

        self._pub_setpoint = self.create_publisher(TwistStamped, "target/twist", 10)

        self._algorithm = self._build_algorithm()

        self._timer = self.create_timer(1.0 / max(self._rate_hz, 1e-6), self._tick)
        self.get_logger().info(
            "SwarmAgent ready: waits for swarm/goal, takes off, then runs algorithm."
        )

    def _own_odom_topic(self) -> str:
        ns = (self.get_namespace() or "/").rstrip("/")
        return f"{ns}/odometry" if ns else "/odometry"

    def _build_algorithm(self):
        algo = str(self.get_parameter("algorithm").value).strip().lower()
        if algo not in ("reynoids", "reynolds"):
            raise RuntimeError(f"Unsupported algorithm: {algo!r}")

        takeoff_alt = float(self.get_parameter("takeoff_alt").value)
        cfg = ReynoidsConfig(
            r_neighbor=float(self.get_parameter("r_neighbor").value),
            neighbor_timeout_s=float(self.get_parameter("neighbor_timeout_s").value),
            min_sep=float(self.get_parameter("min_sep").value),
            k_sep=float(self.get_parameter("k_sep").value),
            k_align=float(self.get_parameter("k_align").value),
            k_coh=float(self.get_parameter("k_coh").value),
            k_goal=float(self.get_parameter("k_goal").value),
            v_max=float(self.get_parameter("v_max").value),
            use_3d=bool(self.get_parameter("use_3d").value),
            alt_hold=takeoff_alt,
            k_alt=float(self.get_parameter("k_alt").value),
        )
        return ReynoidsAlgorithm(cfg)

    def _set_neighbor_topics(self, topics: list[str]) -> None:
        topics = [t for t in topics if t]
        topics = sorted(set(topics))
        if topics == self._current_neighbor_topics:
            return

        for sub in list(self._neighbor_subs):
            try:
                self.destroy_subscription(sub)
            except Exception:
                pass
        self._neighbor_subs = []
        self._neighbors_by_topic.clear()
        self._current_neighbor_topics = topics

        for topic in topics:
            self._neighbor_subs.append(
                self.create_subscription(
                    Odometry,
                    topic,
                    partial(self._on_neighbor_odom, topic=topic),
                    10,
                )
            )

    def _on_self_odom(self, msg: Odometry) -> None:
        self._self_odom = msg

    def _on_goal(self, msg: PoseStamped) -> None:
        self._goal = msg
        if self._state == AgentState.WAIT_GOAL:
            self._state = AgentState.TAKEOFF
            self._takeoff_reached_s = 0.0

    def _on_members(self, msg: SwarmMembers) -> None:
        own_odom = self._own_odom_topic()
        neighbor_topics: list[str] = []
        for member in msg.members:
            topic = str(member.odom_topic)
            if not topic or topic == own_odom:
                continue
            neighbor_topics.append(topic)
        self._set_neighbor_topics(neighbor_topics)

    def _on_neighbor_odom(self, msg: Odometry, topic: str) -> None:
        self._neighbors_by_topic[topic] = (msg, self.get_clock().now().nanoseconds)

    def _neighbors(self, now_ns: int) -> list[Odometry]:
        timeout_ns = int(
            float(self.get_parameter("neighbor_timeout_s").value) * 1_000_000_000
        )
        return [
            od
            for (od, stamp_ns) in self._neighbors_by_topic.values()
            if now_ns - stamp_ns <= timeout_ns
        ]

    def _tick(self) -> None:
        if self._self_odom is None:
            return
        if self._goal is None:
            return

        dt_s = 1.0 / max(self._rate_hz, 1e-6)
        now_ns = self.get_clock().now().nanoseconds

        if self._state == AgentState.TAKEOFF:
            takeoff_alt = float(self.get_parameter("takeoff_alt").value)
            tol = float(self.get_parameter("takeoff_reached_tol").value)
            hold_s = float(self.get_parameter("takeoff_hold_s").value)
            v_max = float(self.get_parameter("v_max").value)
            k_alt = float(self.get_parameter("k_alt").value)

            z = float(self._self_odom.pose.pose.position.z)
            z_err = takeoff_alt - z
            vz = max(-v_max, min(v_max, k_alt * z_err))
            if abs(z_err) <= tol:
                vz = 0.0

            sp = TwistStamped()
            sp.header.stamp = self.get_clock().now().to_msg()
            sp.header.frame_id = "map"
            sp.twist.linear.x = 0.0
            sp.twist.linear.y = 0.0
            sp.twist.linear.z = float(vz)
            sp.twist.angular.x = 0.0
            sp.twist.angular.y = 0.0
            sp.twist.angular.z = 0.0
            self._pub_setpoint.publish(sp)

            if abs(z_err) <= tol:
                self._takeoff_reached_s += dt_s
            else:
                self._takeoff_reached_s = 0.0

            if self._takeoff_reached_s >= hold_s:
                self._state = AgentState.MISSION
            return

        if self._state == AgentState.MISSION:
            neighbors = self._neighbors(now_ns)
            setpoint = self._algorithm.compute_setpoint(
                self_odom=self._self_odom,
                neighbors=neighbors,
                goal=self._goal,
                now_ns=now_ns,
            )
            self._pub_setpoint.publish(setpoint)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SwarmAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print(f"Node {node.get_name()} interrupted")
    except Exception as e:
        print(f"Node {node.get_name()} shut down error: {e}")
    finally:
        print(f"Node {node.get_name()} shut down.")


if __name__ == "__main__":
    main()
