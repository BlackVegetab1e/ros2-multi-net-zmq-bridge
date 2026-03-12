from __future__ import annotations
from typing import Any, Type

from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import serialize_message, deserialize_message


def import_msg_type(type_str: str) -> Type[Any]:
    # type_str: "pkg/msg/Type"
    return get_message(type_str)


def to_bytes(msg: Any) -> bytes:
    return serialize_message(msg)


def from_bytes(payload: bytes, msg_type: Type[Any]) -> Any:
    return deserialize_message(payload, msg_type)