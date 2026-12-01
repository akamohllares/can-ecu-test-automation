"""A deterministic virtual CAN bus with a simulated clock.

Real HIL benches run in real time. For automated regression tests it is more
useful to run in *simulated* time: every test is reproducible and a 10-second
scenario runs in milliseconds. The frame format mirrors python-can's
`can.Message` (arbitration_id, data, timestamp), so the ECU model and the test
bench could be pointed at a real interface later.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Callable, Protocol


@dataclass(frozen=True)
class Frame:
    arbitration_id: int
    data: bytes
    timestamp: float  # seconds of simulated time
    sender: str = ""

    def __str__(self) -> str:
        return f"{self.timestamp:9.3f}  0x{self.arbitration_id:03X}  [{len(self.data)}]  {self.data.hex(' ').upper()}  ({self.sender})"


class Node(Protocol):
    name: str

    def on_frame(self, frame: Frame) -> None: ...
    def tick(self, now_ms: int) -> None: ...


class VirtualBus:
    def __init__(self, tick_ms: int = 1):
        self.tick_ms = tick_ms
        self.now_ms = 0
        self._nodes: list[Node] = []
        self._pending: deque[Frame] = deque()
        self.trace: list[Frame] = []
        self._listeners: list[Callable[[Frame], None]] = []

    # -- wiring ---------------------------------------------------------
    def attach(self, node: Node) -> None:
        self._nodes.append(node)

    def add_listener(self, fn: Callable[[Frame], None]) -> None:
        self._listeners.append(fn)

    # -- traffic --------------------------------------------------------
    def send(self, arbitration_id: int, data: bytes, sender: str) -> None:
        self._pending.append(Frame(arbitration_id, bytes(data), self.now_ms / 1000, sender))

    def _deliver(self) -> None:
        while self._pending:
            frame = self._pending.popleft()
            self.trace.append(frame)
            for fn in self._listeners:
                fn(frame)
            for node in self._nodes:
                if node.name != frame.sender:
                    node.on_frame(frame)

    # -- time -----------------------------------------------------------
    def run(self, duration_ms: int) -> None:
        end = self.now_ms + duration_ms
        while self.now_ms < end:
            self.now_ms += self.tick_ms
            for node in self._nodes:
                node.tick(self.now_ms)
            self._deliver()

    def export_trace(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as f:
            f.write("  time[s]  ID     DLC  data                     (sender)\n")
            for frame in self.trace:
                f.write(str(frame) + "\n")
