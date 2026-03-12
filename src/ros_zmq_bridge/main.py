from __future__ import annotations
import os
import sys
import argparse

import rclpy

from .config import load_config
from .bridge_node import BridgeNode


def parse_args():
    p = argparse.ArgumentParser("ros_zmq_bridge")
    p.add_argument("--side", choices=["eth", "wlan"], required=True, help="Which side this instance serves.")
    p.add_argument("--config", required=True, help="Path to cfg/bridge.yaml inside container.")
    return p.parse_args()


def main():
    args = parse_args()
    cfg = load_config(args.config)

    rclpy.init()
    node = BridgeNode(side=args.side, cfg=cfg, config_path=args.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()