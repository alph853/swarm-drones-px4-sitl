from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from uavcons_interfaces.srv import SetGoalPose


class MissionPlanner(Node):
    """
    Minimal mission planner:
    - Publishes a global goal as PoseStamped on `swarm/goal` (relative; use namespaces/remaps in launch).
    - Goal is set via a service call to `swarm/set_goal` (relative; required).
    """

    def __init__(self) -> None:
        super().__init__("mission_planner")

        self.declare_parameter("publish_hz", 2.0)

        goal_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_goal = self.create_publisher(PoseStamped, "swarm/goal", goal_qos)
        self.srv_set_goal = self.create_service(
            SetGoalPose, "swarm/set_goal", self._on_set_goal
        )

        hz = float(self.get_parameter("publish_hz").value)
        self._timer = self.create_timer(1.0 / max(hz, 0.1), self._tick)

        self._current_goal: PoseStamped | None = None

        self.get_logger().info(
            "MissionPlanner ready: call swarm/set_goal to start publishing swarm/goal."
        )

    def _on_set_goal(
        self, request: SetGoalPose.Request, response: SetGoalPose.Response
    ):
        goal = request.goal
        if not goal.header.frame_id:
            goal.header.frame_id = "map"

        self._current_goal = goal

        response.accepted = True
        response.message = "Goal updated; publishing swarm/goal."
        return response

    def _tick(self) -> None:
        if self._current_goal is None:
            return

        msg = PoseStamped()
        msg.header = self._current_goal.header
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose = self._current_goal.pose
        self.pub_goal.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionPlanner()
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
