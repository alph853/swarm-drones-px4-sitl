from __future__ import annotations

import re

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from uavcons_interfaces.msg import SwarmMember, SwarmMembers


def _parse_px4_odom_topic(topic: str) -> tuple[int, str] | None:
    """
    Parse a fully-qualified odometry topic into (vehicle_id, vehicle_namespace).

    Expected shape: `/<any>/<prefix>/px4_<id>/odometry`
    """
    if not topic or not topic.startswith("/"):
        return None

    parts = [p for p in topic.split("/") if p]
    if len(parts) < 2:
        return None
    if parts[-1] != "odometry":
        return None

    match = re.fullmatch(r"px4_(\d+)", parts[-2])
    if not match:
        return None

    vehicle_id = int(match.group(1))
    vehicle_namespace = "/" + "/".join(parts[:-1])
    return (vehicle_id, vehicle_namespace)


class SwarmRegistry(Node):
    """
    Publishes current swarm membership to `swarm/members` (transient_local).

    Current discovery strategy (no heartbeat yet):
    - Periodically scans the ROS graph for odometry topics:
        - `.../px4_<id>/odometry` (vehicle <id>, under any prefix/namespace)

    Any node can late-join by subscribing to `swarm/members`.
    """

    def __init__(self) -> None:
        super().__init__("swarm_registry")

        self.declare_parameter("publish_period_s", 0.5)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub = self.create_publisher(SwarmMembers, "swarm/members", qos)

        self._last_published_ids: list[int] = []
        period_s = float(self.get_parameter("publish_period_s").value)
        self._timer = self.create_timer(max(period_s, 0.1), self._tick)

        self.get_logger().info("SwarmRegistry running: publishing swarm/members")

    def _discover_vehicle_ids(self) -> list[int]:
        vehicle_ids: set[int] = set()
        for topic_name, _types in self.get_topic_names_and_types():
            parsed = _parse_px4_odom_topic(topic_name)
            if parsed is not None:
                vehicle_ids.add(parsed[0])
        return sorted(vehicle_ids)

    def _tick(self) -> None:
        discovered: dict[int, tuple[str, str]] = {}
        for topic_name, _types in self.get_topic_names_and_types():
            parsed = _parse_px4_odom_topic(topic_name)
            if parsed is None:
                continue
            vehicle_id, vehicle_namespace = parsed
            discovered.setdefault(vehicle_id, (topic_name, vehicle_namespace))

        vehicle_ids = sorted(discovered.keys())
        if vehicle_ids == self._last_published_ids:
            return

        msg = SwarmMembers()
        msg.stamp = self.get_clock().now().to_msg()
        msg.members = []
        for vehicle_id in vehicle_ids:
            odom_topic, vehicle_namespace = discovered[vehicle_id]

            member = SwarmMember()
            member.vehicle_id = int(vehicle_id)
            member.ros_namespace = str(vehicle_namespace)
            member.odom_topic = str(odom_topic)
            msg.members.append(member)

        self._pub.publish(msg)
        self._last_published_ids = vehicle_ids


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SwarmRegistry()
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
