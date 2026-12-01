"""Test bench: wires the bus, rest-bus simulation and DUT together and offers
helpers that read like a HIL test script (set speed, wait, check signal)."""
from __future__ import annotations

from pathlib import Path

from .bus import Frame, VirtualBus
from .codec import Network
from .nodes import BodyControlECU, PowertrainSim

DEFAULT_NETWORK = Path(__file__).resolve().parent.parent / "config" / "network.json"


class TestBench:
    __test__ = False  # tell pytest this is not a test class

    def __init__(self, network_file: str | Path = DEFAULT_NETWORK):
        self.net = Network.from_json(network_file)
        self.bus = VirtualBus(tick_ms=1)
        self.pcm = PowertrainSim(self.bus, self.net)
        self.dut = BodyControlECU(self.bus, self.net)
        self.bus.attach(self.pcm)
        self.bus.attach(self.dut)

    # -- stimulus -----------------------------------------------------------
    def set_speed(self, kmh: float) -> None:
        self.pcm.speed = kmh

    def set_gear(self, gear: str) -> None:
        self.pcm.gear = {"P": 0, "R": 1, "N": 2, "D": 3, "S": 4}[gear]

    def request(self, lock_request: str) -> None:
        msg = self.net["DOOR_COMMAND"]
        value = {"NONE": 0, "LOCK": 1, "UNLOCK": 2}[lock_request]
        self.bus.send(msg.frame_id, msg.encode({"LockRequest": value}), "TESTER")

    def wait(self, ms: int) -> None:
        self.bus.run(ms)

    # -- observation --------------------------------------------------------
    def frames(self, message: str, since_s: float = 0.0) -> list[Frame]:
        fid = self.net[message].frame_id
        return [f for f in self.bus.trace if f.arbitration_id == fid and f.timestamp >= since_s]

    def last(self, message: str) -> dict[str, float]:
        frames = self.frames(message)
        if not frames:
            raise AssertionError(f"No {message} frame received")
        return self.net[message].decode(frames[-1].data)

    def signal(self, message: str, name: str) -> float:
        return self.last(message)[name]

    def cycle_times_ms(self, message: str, since_s: float = 0.0) -> list[float]:
        ts = [f.timestamp for f in self.frames(message, since_s)]
        return [round((b - a) * 1000, 3) for a, b in zip(ts, ts[1:])]
