from __future__ import annotations
import zmq


def make_pub(endpoint: str, snd_hwm: int = 5) -> zmq.Socket:
    ctx = zmq.Context.instance()
    s = ctx.socket(zmq.PUB)
    s.setsockopt(zmq.SNDHWM, snd_hwm)
    s.setsockopt(zmq.LINGER, 0)
    # For ipc://, "bind" is usually best for the side that "owns" the socket path
    # We'll always bind for PUB and connect for SUB by convention to simplify.
    s.bind(endpoint)
    return s


def make_sub(endpoint: str, subscriptions: list[bytes], rcv_hwm: int = 50) -> zmq.Socket:
    ctx = zmq.Context.instance()
    s = ctx.socket(zmq.SUB)
    s.setsockopt(zmq.RCVHWM, rcv_hwm)
    s.setsockopt(zmq.LINGER, 0)
    for sub in subscriptions:
        s.setsockopt(zmq.SUBSCRIBE, sub)
    s.connect(endpoint)
    return s