from __future__ import annotations
import os
import time
import threading
import queue
from typing import Dict, Any, Callable, Tuple, Type

import zmq

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from .config import BridgeConfig, Route
from .ros_dynamic import import_msg_type, to_bytes, from_bytes
from .qos_utils import infer_qos_from_publishers
from .rate_limit import RateLimiter
from .zmq_transport import make_pub, make_sub


class BridgeNode(Node):
    """
    One side of the bridge. It can:
      - export: ROS topic -> ZMQ (PUB)
      - import: ZMQ -> ROS topic (publisher)
    """

    def __init__(self, side: str, cfg: BridgeConfig, config_path: str):
        super().__init__(f"ros_zmq_bridge_{side}")
        assert side in ("eth", "wlan")
        self.side = side
        self.cfg = cfg
        self.config_path = config_path

        # Endpoints (two pipes)
        # Convention:
        #   PUB binds, SUB connects
        pub_ep = os.environ.get("ZMQ_PUB", "").strip()
        sub_ep = os.environ.get("ZMQ_SUB", "").strip()
        if not pub_ep or not sub_ep:
            raise RuntimeError("Environment variables ZMQ_PUB and ZMQ_SUB must be set.")

        self.get_logger().info(f"side={side} config={config_path}")
        self.get_logger().info(f"ZMQ_PUB(bind)={pub_ep}")
        self.get_logger().info(f"ZMQ_SUB(connect)={sub_ep}")

        # Determine which routes to export/import for this side
        self.export_routes: list[Route] = []
        self.import_routes: list[Route] = []

        for r in cfg.routes:
            if r.direction == "both":
                self.export_routes.append(r)
                self.import_routes.append(r)
            elif r.direction == "eth_to_wlan":
                if side == "eth":
                    self.export_routes.append(r)
                else:
                    self.import_routes.append(r)
            elif r.direction == "wlan_to_eth":
                if side == "wlan":
                    self.export_routes.append(r)
                else:
                    self.import_routes.append(r)

        # Prepare route metadata
        self.route_msg_type: Dict[str, Type[Any]] = {}
        for r in cfg.routes:
            self.route_msg_type[r.name] = import_msg_type(r.type)

        # ZMQ sockets
        # PUB: bind
        self.zmq_pub = make_pub(pub_ep, snd_hwm=int(os.environ.get("ZMQ_SNDHWM", "5")))
        # SUB: connect with route-name filters
        subs = [r.name.encode("utf-8") for r in self.import_routes]
        self.zmq_sub = make_sub(sub_ep, subs, rcv_hwm=int(os.environ.get("ZMQ_RCVHWM", "50")))

        # ROS pubs for imported routes
        self.ros_publishers: Dict[str, Any] = {}
        self.ros_pub_qos: Dict[str, QoSProfile] = {}

        for r in self.import_routes:
            qos = infer_qos_from_publishers(self, r.topic)  # best effort guess
            msg_t = self.route_msg_type[r.name]
            pub = self.create_publisher(msg_t, r.topic, qos)
            self.ros_publishers[r.name] = pub
            self.ros_pub_qos[r.name] = qos

        # ROS subs for exported routes
        self.ros_subscriptions = []
        self.export_limiters: Dict[str, RateLimiter] = {}
        for r in self.export_routes:
            qos = infer_qos_from_publishers(self, r.topic)
            self.export_limiters[r.name] = RateLimiter(r.max_hz)

            msg_t = self.route_msg_type[r.name]

            def _make_cb(route_name: str) -> Callable[[Any], None]:
                limiter = self.export_limiters[route_name]

                def _cb(msg: Any) -> None:
                    if not limiter.allow():
                        return
                    payload = to_bytes(msg)
                    # multipart: [route_key, payload]
                    self.zmq_pub.send_multipart([route_name.encode("utf-8"), payload])
                return _cb

            sub = self.create_subscription(msg_t, r.topic, _make_cb(r.name), qos)
            self.ros_subscriptions.append(sub)

        # ZMQ receiver thread -> queue -> ROS publish in timer
        self._rx_q: "queue.Queue[Tuple[str, bytes]]" = queue.Queue(maxsize=int(os.environ.get("RX_QUEUE_MAX", "200")))
        self._stop = threading.Event()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

        # Timer to publish received packets
        self._timer = self.create_timer(0.005, self._drain_rx_queue)  # 200Hz

        # Print summary
        self._print_summary()

    def _print_summary(self) -> None:
        self.get_logger().info("=== Bridge Summary ===")
        self.get_logger().info(f"Export routes ({len(self.export_routes)}):")
        for r in self.export_routes:
            self.get_logger().info(f"  [ROS->{self.side} ZMQ] {r.name}: {r.topic} ({r.type}) max_hz={r.max_hz}")
        self.get_logger().info(f"Import routes ({len(self.import_routes)}):")
        for r in self.import_routes:
            qos = self.ros_pub_qos.get(r.name)
            self.get_logger().info(f"  [{self.side} ZMQ->ROS] {r.name}: {r.topic} ({r.type}) qos={qos}")
        self.get_logger().info("======================")

    def _rx_loop(self) -> None:
        poller = zmq.Poller()
        poller.register(self.zmq_sub, zmq.POLLIN)
        while not self._stop.is_set():
            try:
                events = dict(poller.poll(timeout=100))
                if self.zmq_sub in events and events[self.zmq_sub] == zmq.POLLIN:
                    parts = self.zmq_sub.recv_multipart(flags=0)
                    if len(parts) != 2:
                        continue
                    route_key = parts[0].decode("utf-8", errors="ignore")
                    payload = parts[1]
                    try:
                        self._rx_q.put_nowait((route_key, payload))
                    except queue.Full:
                        # drop if queue is full (keep system stable)
                        pass
            except Exception:
                # avoid tight loop on errors
                time.sleep(0.01)

    def _drain_rx_queue(self) -> None:
        # publish in ROS thread context
        n = 0
        while n < 100:  # cap per tick
            try:
                route_key, payload = self._rx_q.get_nowait()
            except queue.Empty:
                break

            pub = self.ros_publishers.get(route_key)
            msg_t = self.route_msg_type.get(route_key)
            if pub is None or msg_t is None:
                continue
            try:
                msg = from_bytes(payload, msg_t)
                pub.publish(msg)
            except Exception:
                # ignore bad packets
                pass
            n += 1

    def destroy_node(self) -> bool:
        self._stop.set()
        try:
            self._rx_thread.join(timeout=1.0)
        except Exception:
            pass
        try:
            self.zmq_pub.close(0)
            self.zmq_sub.close(0)
        except Exception:
            pass
        return super().destroy_node()