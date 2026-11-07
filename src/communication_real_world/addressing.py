"""
Node addressing "type/number" and a routing table for the binary protocol.

The addressing scheme, numbering and wire format are the gesture-cine-control project's
own design ("address = device type + number", routes stored in JSON). They are not
derived from any vendor protocol.

An address takes 2 bytes: [type:u8][number:u8].
  * type   — node class (DeviceType); 0 = any node / address not set;
  * number — node number within the class; 0xFF = all nodes of the class.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass
from typing import Any, ClassVar, Dict, Iterable, List, Mapping, Optional, Tuple, Union


class DeviceType:
    """Node classes. The values are part of the wire format — do not change."""
    BROADCAST = 0x00          # any node / address not set
    MOBILE_NODE = 0x01        # the phone "brain" (Xiaomi 14T Pro): gestures, composition, LLM
    FLIGHT_CONTROLLER = 0x02  # flight controller of one's own quadcopter (SpeedyBee F405 / Betaflight)
    CAMERA_DRONE = 0x03       # closed camera platform (DJI Neo 2) — no control API
    SIMULATOR = 0x04          # Python simulator (simulator/)
    GROUND_STATION = 0x05     # PC / visualizer / debugging
    REASONING = 0x06          # LLM / reasoning layer
    # 0x07 — a former node type was removed by the author's decision on 2026-11-01; do not reuse the value (wire format).

    NAMES: ClassVar[Dict[int, str]] = {
        BROADCAST: "broadcast",
        MOBILE_NODE: "mobile_node",
        FLIGHT_CONTROLLER: "flight_controller",
        CAMERA_DRONE: "camera_drone",
        SIMULATOR: "simulator",
        GROUND_STATION: "ground_station",
        REASONING: "reasoning",
    }

    @classmethod
    def name(cls, value: int) -> str:
        return cls.NAMES.get(int(value), f"type_{int(value)}")

    @classmethod
    def parse(cls, value: Union[int, str]) -> int:
        """Accepts a code (0..255) or a class name ("flight_controller")."""
        if isinstance(value, bool):
            raise TypeError("device type cannot be bool")
        if isinstance(value, int):
            if not 0 <= value <= 0xFF:
                raise ValueError(f"device type out of range 0..255: {value}")
            return value
        if isinstance(value, str):
            text = value.strip().lower()
            for code, name in cls.NAMES.items():
                if name == text:
                    return code
            if text.isdigit():
                return cls.parse(int(text))
            raise ValueError(f"unknown device type: {value!r}")
        raise TypeError(f"device type must be int or str, got {type(value).__name__}")


@dataclass(frozen=True, order=True)
class Address:
    """Node address "type/number", 2 bytes in the frame."""
    type: int
    number: int

    SIZE: ClassVar[int] = 2
    ANY_NUMBER: ClassVar[int] = 0xFF
    BROADCAST: ClassVar["Address"]  # assigned after the class is declared

    def __post_init__(self) -> None:
        for field_name in ("type", "number"):
            value = getattr(self, field_name)
            if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 0xFF:
                raise ValueError(f"Address.{field_name} must be an integer 0..255, got {value!r}")

    # --- wire format ---
    def pack(self) -> bytes:
        return bytes((self.type, self.number))

    @classmethod
    def unpack(cls, data: bytes) -> "Address":
        if len(data) < cls.SIZE:
            raise ValueError("data too short for an address (2 bytes needed)")
        return cls(data[0], data[1])

    # --- semantics ---
    @property
    def is_broadcast(self) -> bool:
        return self.type == DeviceType.BROADCAST

    @property
    def is_type_wide(self) -> bool:
        return self.number == self.ANY_NUMBER

    def matches(self, node: "Address") -> bool:
        """Whether a frame with dst=self is addressed to the specific node `node`."""
        if self.type == DeviceType.BROADCAST:
            return True
        if self.type != node.type:
            return False
        return self.number == self.ANY_NUMBER or self.number == node.number

    @property
    def type_name(self) -> str:
        return DeviceType.name(self.type)

    def __str__(self) -> str:
        return f"{self.type}/{self.number}"

    # --- parsing from text/JSON ---
    @staticmethod
    def _parse_number(value: Union[int, str]) -> int:
        if isinstance(value, str):
            text = value.strip().lower()
            if text in ("*", "any", "all"):
                return Address.ANY_NUMBER
            return int(text)
        if isinstance(value, bool):
            raise TypeError("node number cannot be bool")
        return int(value)

    @classmethod
    def parse(cls, text: str) -> "Address":
        """«2/1», «flight_controller/1», «simulator/*»."""
        parts = text.strip().split("/")
        if len(parts) != 2:
            raise ValueError(f"address must look like type/number, got {text!r}")
        return cls(DeviceType.parse(parts[0].strip()), cls._parse_number(parts[1]))

    @classmethod
    def from_json(cls, obj: Any) -> "Address":
        """dict {"type": .., "number": ..} | "2/1" | [2, 1] | Address."""
        if isinstance(obj, Address):
            return obj
        if isinstance(obj, str):
            return cls.parse(obj)
        if isinstance(obj, (list, tuple)) and len(obj) == 2:
            return cls(DeviceType.parse(obj[0]), cls._parse_number(obj[1]))
        if isinstance(obj, Mapping):
            if "type" not in obj:
                raise ValueError("the address has no type field")
            return cls(DeviceType.parse(obj["type"]), cls._parse_number(obj.get("number", 0)))
        raise TypeError(f"could not parse an address from {obj!r}")


Address.BROADCAST = Address(DeviceType.BROADCAST, 0)


@dataclass(frozen=True)
class Route:
    """A routing table row: where (via/endpoint) to send frames for dst."""
    via: str
    dst_type: Optional[int] = None      # None → default route (any type)
    dst_number: Optional[int] = None    # None → any number within the type
    endpoint: Optional[str] = None
    profile: Optional[str] = None
    comment: str = ""

    TRANSPORTS: ClassVar[Tuple[str, ...]] = ("udp", "tcp", "serial", "usb", "local", "vendor_app", "drop")

    @property
    def is_default(self) -> bool:
        return self.dst_type is None

    @property
    def specificity(self) -> int:
        """2 — exact address, 1 — whole type, 0 — default route."""
        if self.dst_type is None:
            return 0
        return 1 if self.dst_number is None else 2

    @property
    def delivers(self) -> bool:
        return self.via != "drop"

    def matches(self, dst: Address) -> bool:
        if self.dst_type is None:
            return True
        if self.dst_type != dst.type:
            return False
        return self.dst_number is None or self.dst_number == dst.number

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "Route":
        via = str(data.get("via", "drop")).strip().lower()
        if via not in cls.TRANSPORTS:
            raise ValueError(f"unknown route transport: {via!r} (allowed: {cls.TRANSPORTS})")
        dst = data.get("dst", "default")
        if isinstance(dst, str) and dst.strip().lower() in ("default", "*", "any"):
            dst_type: Optional[int] = None
            dst_number: Optional[int] = None
        else:
            addr = Address.from_json(dst)
            dst_type = addr.type
            dst_number = None if addr.number == Address.ANY_NUMBER else addr.number
        endpoint = data.get("endpoint")
        profile = data.get("profile")
        return cls(
            via=via,
            dst_type=dst_type,
            dst_number=dst_number,
            endpoint=None if endpoint is None else str(endpoint),
            profile=None if profile is None else str(profile),
            comment=str(data.get("comment", "")),
        )

    def __str__(self) -> str:
        if self.dst_type is None:
            target = "default"
        else:
            num = "*" if self.dst_number is None else str(self.dst_number)
            target = f"{self.dst_type}/{num}"
        return f"{target} -> {self.via}" + (f"({self.endpoint})" if self.endpoint else "")


class RoutingTable:
    """
    Routing table loaded from JSON (profiles/routes.json).

    Address resolution: first an exact type/number match, then a route
    for the whole type (number = "*"), then the default route ("dst": "default").
    Within one level the order of rows in the file is preserved.
    """

    def __init__(self, routes: Iterable[Route] = (), local_address: Optional[Address] = None,
                 description: str = "") -> None:
        # sorted() is stable: with equal specificity the order from the JSON is preserved
        self.routes: List[Route] = sorted(routes, key=lambda r: -r.specificity)
        self.local_address = local_address
        self.description = description
        self.source_path: Optional[str] = None

    @staticmethod
    def default_path() -> str:
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        return os.path.join(root, "profiles", "routes.json")

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "RoutingTable":
        version = data.get("schema_version", 1)
        if version != 1:
            raise ValueError(f"unsupported routing table version: {version}")
        raw_routes = data.get("routes", [])
        if not isinstance(raw_routes, list):
            raise ValueError("routes must be a list")
        routes = [Route.from_dict(item) for item in raw_routes]
        local = data.get("local_address")
        local_address = Address.from_json(local) if local is not None else None
        return cls(routes, local_address, str(data.get("description", "")))

    @classmethod
    def from_json(cls, path: Optional[str] = None) -> "RoutingTable":
        path = path or cls.default_path()
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        table = cls.from_dict(data)
        table.source_path = path
        return table

    def resolve(self, dst: Optional[Address]) -> Optional[Route]:
        """Routes for a destination address (None → broadcast address)."""
        if dst is None:
            dst = Address.BROADCAST
        for route in self.routes:
            if route.matches(dst):
                return route
        return None

    def resolve_packet(self, packet: Any) -> Optional[Route]:
        return self.resolve(getattr(packet, "dst", None))

    def is_deliverable(self, dst: Optional[Address]) -> bool:
        route = self.resolve(dst)
        return route is not None and route.delivers

    def __len__(self) -> int:
        return len(self.routes)

    def __iter__(self):
        return iter(self.routes)
