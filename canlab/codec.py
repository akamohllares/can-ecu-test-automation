"""Signal encoding/decoding for CAN frames, driven by a DBC-like JSON file.

Signals use Intel (little-endian) byte order:
    physical_value = raw_value * factor + offset
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path


class SignalRangeError(ValueError):
    pass


@dataclass(frozen=True)
class SignalDef:
    name: str
    start_bit: int
    length: int
    factor: float = 1.0
    offset: float = 0.0
    min: float = 0.0
    max: float = 0.0
    unit: str = ""
    values: dict = field(default_factory=dict)

    @property
    def raw_max(self) -> int:
        return (1 << self.length) - 1

    def to_raw(self, physical: float) -> int:
        if not (self.min <= physical <= self.max):
            raise SignalRangeError(f"{self.name}={physical} outside [{self.min}, {self.max}] {self.unit}")
        raw = round((physical - self.offset) / self.factor)
        if not 0 <= raw <= self.raw_max:
            raise SignalRangeError(f"{self.name} raw value {raw} does not fit in {self.length} bits")
        return raw

    def to_physical(self, raw: int) -> float:
        value = raw * self.factor + self.offset
        return int(value) if float(value).is_integer() else value


@dataclass(frozen=True)
class MessageDef:
    name: str
    frame_id: int
    sender: str
    dlc: int
    cycle_ms: int
    signals: tuple[SignalDef, ...]

    def signal(self, name: str) -> SignalDef:
        for s in self.signals:
            if s.name == name:
                return s
        raise KeyError(f"{self.name} has no signal {name}")

    def encode(self, values: dict[str, float], *, raw: dict[str, int] | None = None) -> bytes:
        """Encode physical values. `raw` lets a test inject raw bit patterns (fault injection)."""
        payload = 0
        for s in self.signals:
            if raw and s.name in raw:
                r = raw[s.name] & s.raw_max
            else:
                r = s.to_raw(values.get(s.name, max(s.min, s.offset)))
            payload |= r << s.start_bit
        return payload.to_bytes(self.dlc, "little")

    def decode(self, data: bytes) -> dict[str, float]:
        payload = int.from_bytes(bytes(data).ljust(self.dlc, b"\x00"), "little")
        return {s.name: s.to_physical((payload >> s.start_bit) & s.raw_max) for s in self.signals}

    def decode_raw(self, data: bytes) -> dict[str, int]:
        payload = int.from_bytes(bytes(data).ljust(self.dlc, b"\x00"), "little")
        return {s.name: (payload >> s.start_bit) & s.raw_max for s in self.signals}


class Network:
    """All messages of a CAN network, looked up by name or frame ID."""

    def __init__(self, messages: list[MessageDef]):
        self._by_name = {m.name: m for m in messages}
        self._by_id = {m.frame_id: m for m in messages}

    @classmethod
    def from_json(cls, path: str | Path) -> "Network":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        messages = []
        for m in data["messages"]:
            signals = tuple(
                SignalDef(**{k: v for k, v in s.items() if k in SignalDef.__dataclass_fields__})
                for s in m["signals"]
            )
            messages.append(MessageDef(m["name"], int(m["id"], 16), m["sender"], m["dlc"], m["cycle_ms"], signals))
        return cls(messages)

    def __getitem__(self, name: str) -> MessageDef:
        return self._by_name[name]

    def by_id(self, frame_id: int) -> MessageDef | None:
        return self._by_id.get(frame_id)

    @property
    def messages(self) -> list[MessageDef]:
        return list(self._by_name.values())
