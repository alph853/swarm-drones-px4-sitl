from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry


Vec3 = Tuple[float, float, float]


def v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_scale(a: Vec3, s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def v_norm(a: Vec3) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def v_clip_norm(a: Vec3, max_norm: float) -> Vec3:
    n = v_norm(a)
    if n <= 1e-9 or n <= max_norm:
        return a
    return v_scale(a, max_norm / n)


@dataclass(frozen=True)
class ReynoidsConfig:
    r_neighbor: float = 6.0
    min_sep: float = 1.5
    neighbor_timeout_s: float = 0.5

    k_sep: float = 1.0
    k_align: float = 0.3
    k_coh: float = 0.6
    k_goal: float = 0.5

    v_max: float = 4.0

    use_3d: bool = False
    alt_hold: float = 2.0
    k_alt: float = 1.0


class ReynoidsAlgorithm:
    def __init__(self, cfg: ReynoidsConfig) -> None:
        self._cfg = cfg

    def compute_setpoint(
        self,
        *,
        self_odom: Odometry,
        neighbors: list[Odometry],
        goal: PoseStamped | None,
        now_ns: int,
    ) -> TwistStamped:
        cfg = self._cfg

        p_i: Vec3 = (
            float(self_odom.pose.pose.position.x),
            float(self_odom.pose.pose.position.y),
            float(self_odom.pose.pose.position.z),
        )
        v_i: Vec3 = (
            float(self_odom.twist.twist.linear.x),
            float(self_odom.twist.twist.linear.y),
            float(self_odom.twist.twist.linear.z),
        )

        if goal is not None:
            p_goal: Vec3 = (
                float(goal.pose.position.x),
                float(goal.pose.position.y),
                float(goal.pose.position.z),
            )
        else:
            p_goal = p_i

        neigh: list[tuple[Vec3, Vec3]] = []
        for od in neighbors:
            p_j: Vec3 = (
                float(od.pose.pose.position.x),
                float(od.pose.pose.position.y),
                float(od.pose.pose.position.z),
            )
            d = v_sub(p_j, p_i)
            dist = v_norm(d)
            if dist < 1e-6 or dist > cfg.r_neighbor:
                continue
            v_j: Vec3 = (
                float(od.twist.twist.linear.x),
                float(od.twist.twist.linear.y),
                float(od.twist.twist.linear.z),
            )
            neigh.append((p_j, v_j))

        u_sep: Vec3 = (0.0, 0.0, 0.0)
        u_align: Vec3 = (0.0, 0.0, 0.0)
        u_coh: Vec3 = (0.0, 0.0, 0.0)

        if len(neigh) > 0:
            for (p_j, _) in neigh:
                diff = v_sub(p_i, p_j)
                dist = max(1e-6, v_norm(diff))
                w = 1.0 / (dist * dist)
                if dist < cfg.min_sep:
                    w *= (cfg.min_sep / dist)
                u_sep = v_add(u_sep, v_scale(diff, w))

            v_avg: Vec3 = (0.0, 0.0, 0.0)
            for (_, v_j) in neigh:
                v_avg = v_add(v_avg, v_j)
            v_avg = v_scale(v_avg, 1.0 / len(neigh))
            u_align = v_sub(v_avg, v_i)

            p_cent: Vec3 = (0.0, 0.0, 0.0)
            for (p_j, _) in neigh:
                p_cent = v_add(p_cent, p_j)
            p_cent = v_scale(p_cent, 1.0 / len(neigh))
            u_coh = v_sub(p_cent, p_i)

        u_goal: Vec3 = v_sub(p_goal, p_i)

        if not cfg.use_3d:
            u_sep = (u_sep[0], u_sep[1], 0.0)
            u_align = (u_align[0], u_align[1], 0.0)
            u_coh = (u_coh[0], u_coh[1], 0.0)
            u_goal = (u_goal[0], u_goal[1], 0.0)

        u: Vec3 = (0.0, 0.0, 0.0)
        u = v_add(u, v_scale(u_sep, cfg.k_sep))
        u = v_add(u, v_scale(u_align, cfg.k_align))
        u = v_add(u, v_scale(u_coh, cfg.k_coh))
        u = v_add(u, v_scale(u_goal, cfg.k_goal))

        v_cmd = v_clip_norm(u, cfg.v_max)

        if not cfg.use_3d:
            z_target = p_goal[2] if goal is not None else cfg.alt_hold
            z_err = z_target - p_i[2]
            vz = max(-cfg.v_max, min(cfg.v_max, cfg.k_alt * z_err))
            v_cmd = (v_cmd[0], v_cmd[1], vz)

        cmd = TwistStamped()
        cmd.header.stamp = self_odom.header.stamp
        cmd.header.frame_id = self_odom.header.frame_id or "map"
        cmd.twist.linear.x = float(v_cmd[0])
        cmd.twist.linear.y = float(v_cmd[1])
        cmd.twist.linear.z = float(v_cmd[2])
        cmd.twist.angular.x = 0.0
        cmd.twist.angular.y = 0.0
        cmd.twist.angular.z = 0.0
        return cmd
