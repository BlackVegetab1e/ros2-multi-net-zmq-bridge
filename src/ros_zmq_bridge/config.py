from __future__ import annotations
from dataclasses import dataclass
from typing import List, Literal, Optional
import yaml


Direction = Literal["eth_to_wlan", "wlan_to_eth", "both"]


@dataclass(frozen=True)
class Route:
    name: str
    direction: Direction
    topic: str
    type: str
    max_hz: float = 0.0  # 0 means no limit


@dataclass(frozen=True)
class BridgeConfig:
    routes: List[Route]


def load_config(path: str) -> BridgeConfig:
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    if not isinstance(data, dict) or "routes" not in data:
        raise ValueError("Config must be a dict with top-level key 'routes'.")

    routes_in = data["routes"]
    if not isinstance(routes_in, list) or len(routes_in) == 0:
        raise ValueError("'routes' must be a non-empty list.")

    routes: List[Route] = []
    seen = set()
    for i, r in enumerate(routes_in):
        if not isinstance(r, dict):
            raise ValueError(f"routes[{i}] must be a dict.")

        name = str(r.get("name", "")).strip()
        direction = str(r.get("direction", "")).strip()
        topic = str(r.get("topic", "")).strip()
        type_str = str(r.get("type", "")).strip()
        max_hz = float(r.get("max_hz", 0.0) or 0.0)

        if not name:
            raise ValueError(f"routes[{i}] missing 'name'.")
        if name in seen:
            raise ValueError(f"Duplicate route name: {name}")
        seen.add(name)

        if direction not in ("eth_to_wlan", "wlan_to_eth", "both"):
            raise ValueError(f"routes[{i}] invalid direction: {direction}")
        if not topic.startswith("/"):
            raise ValueError(f"routes[{i}] topic must start with '/': {topic}")
        if "/msg/" not in type_str:
            raise ValueError(f"routes[{i}] type must look like 'pkg/msg/Type': {type_str}")
        if max_hz < 0:
            raise ValueError(f"routes[{i}] max_hz must be >= 0")

        routes.append(Route(name=name, direction=direction, topic=topic, type=type_str, max_hz=max_hz))

    return BridgeConfig(routes=routes)