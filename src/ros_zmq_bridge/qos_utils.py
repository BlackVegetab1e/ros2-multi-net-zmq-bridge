from __future__ import annotations
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy


def _copy_profile(q: QoSProfile) -> QoSProfile:
    # QoSProfile in rclpy is mutable-like; create a fresh one to be safe
    depth = getattr(q, "depth", 10) or 10
    history = getattr(q, "history", QoSHistoryPolicy.KEEP_LAST)
    prof = QoSProfile(depth=depth, history=history)
    # Copy common fields if present
    for attr in [
        "reliability",
        "durability",
        "deadline",
        "lifespan",
        "liveliness",
        "liveliness_lease_duration",
        "avoid_ros_namespace_conventions",
    ]:
        if hasattr(q, attr):
            try:
                setattr(prof, attr, getattr(q, attr))
            except Exception:
                pass
    return prof


def infer_qos_from_publishers(node: Node, topic: str) -> QoSProfile:
    """
    Try to infer a QoS profile from current publishers on 'topic'.
    If none, fallback to a reasonable default (KEEP_LAST depth=10).
    """
    infos = node.get_publishers_info_by_topic(topic)
    if infos:
        # pick the first publisher's offered QoS as baseline
        offered = infos[0].qos_profile
        return _copy_profile(offered)

    # fallback: system default-ish
    return QoSProfile(depth=10)