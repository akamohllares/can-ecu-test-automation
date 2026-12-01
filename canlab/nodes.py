"""Simulated CAN nodes.

* PowertrainSim - rest-bus simulation of the powertrain ECU (sends VEHICLE_STATUS)
                  with fault-injection hooks.
* BodyControlECU - the device under test (DUT): a simplified Body Control Module
                  implementing speed-dependent auto-lock and signal monitoring.

BCM requirements (the tests in tests/ trace back to these IDs):
  REQ-BCM-01  BCM_STATUS is sent every 100 ms (+/- 10 %).
  REQ-BCM-02  Doors lock automatically when VehicleSpeed >= 15 km/h.
  REQ-BCM-03  Auto-lock does not trigger below 15 km/h.
  REQ-BCM-04  An UNLOCK request is accepted only when VehicleSpeed < 3 km/h.
  REQ-BCM-05  A LOCK request is always accepted.
  REQ-BCM-06  After an unlock, auto-lock re-arms once speed drops below 5 km/h.
  REQ-BCM-07  If VEHICLE_STATUS is missing for > 500 ms, set DTC_SpeedTimeout
              and keep the current lock state.
  REQ-BCM-08  A VehicleSpeed raw value outside 0..300 km/h sets
              DTC_SpeedImplausible and the value is ignored.
  REQ-BCM-09  3 consecutive AliveCounter errors set DTC_AliveCounter.
  REQ-BCM-10  All DTCs heal automatically once the signal is valid again.
  REQ-BCM-11  BcmAliveCounter increments by 1 (mod 16) in every BCM_STATUS.
"""
from __future__ import annotations

from .bus import Frame, VirtualBus
from .codec import Network

AUTOLOCK_SPEED = 15.0
UNLOCK_MAX_SPEED = 3.0
REARM_SPEED = 5.0
SPEED_TIMEOUT_MS = 500
ALIVE_ERROR_LIMIT = 3


class PowertrainSim:
    name = "PCM"

    def __init__(self, bus: VirtualBus, net: Network):
        self.bus, self.msg = bus, net["VEHICLE_STATUS"]
        self.speed = 0.0
        self.rpm = 800.0
        self.gear = 0  # P
        self.alive = 0
        # fault injection
        self.transmitting = True
        self.freeze_alive = False
        self.raw_speed_override: int | None = None
        self._next_ms = 0

    def on_frame(self, frame: Frame) -> None:
        pass

    def tick(self, now_ms: int) -> None:
        if now_ms < self._next_ms:
            return
        self._next_ms = now_ms + self.msg.cycle_ms
        if not self.transmitting:
            return
        raw = {"VehicleSpeed": self.raw_speed_override} if self.raw_speed_override is not None else None
        data = self.msg.encode(
            {"VehicleSpeed": self.speed, "EngineRPM": self.rpm, "GearPosition": self.gear, "AliveCounter": self.alive},
            raw=raw,
        )
        self.bus.send(self.msg.frame_id, data, self.name)
        if not self.freeze_alive:
            self.alive = (self.alive + 1) % 16


class BodyControlECU:
    name = "BCM"

    def __init__(self, bus: VirtualBus, net: Network):
        self.bus = bus
        self.rx_status = net["VEHICLE_STATUS"]
        self.rx_door = net["DOOR_COMMAND"]
        self.tx = net["BCM_STATUS"]

        self.doors_locked = False
        self.autolock_armed = True
        self.autolock_active = False
        self.speed = 0.0

        self.last_status_ms: int | None = None
        self.last_alive: int | None = None
        self.alive_errors = 0
        self.dtc = {"DTC_SpeedTimeout": 0, "DTC_SpeedImplausible": 0, "DTC_AliveCounter": 0}

        self.tx_alive = 0
        self._next_tx_ms = self.tx.cycle_ms

    # -- reception ------------------------------------------------------
    def on_frame(self, frame: Frame) -> None:
        if frame.arbitration_id == self.rx_status.frame_id:
            self._handle_status(frame)
        elif frame.arbitration_id == self.rx_door.frame_id:
            self._handle_door(frame)

    def _handle_status(self, frame: Frame) -> None:
        self.last_status_ms = self.bus.now_ms
        self.dtc["DTC_SpeedTimeout"] = 0
        raw = self.rx_status.decode_raw(frame.data)
        sig = self.rx_status.signal("VehicleSpeed")

        # REQ-BCM-09 alive counter supervision
        alive = raw["AliveCounter"]
        if self.last_alive is not None and alive != (self.last_alive + 1) % 16:
            self.alive_errors += 1
        else:
            self.alive_errors = 0
        self.last_alive = alive
        self.dtc["DTC_AliveCounter"] = int(self.alive_errors >= ALIVE_ERROR_LIMIT)

        # REQ-BCM-08 plausibility
        speed = sig.to_physical(raw["VehicleSpeed"])
        if not (sig.min <= speed <= sig.max):
            self.dtc["DTC_SpeedImplausible"] = 1
            return
        self.dtc["DTC_SpeedImplausible"] = 0
        if self.dtc["DTC_AliveCounter"]:
            return  # do not trust data from a stuck sender
        self.speed = speed
        self._apply_autolock()

    def _apply_autolock(self) -> None:
        if self.speed < REARM_SPEED:
            self.autolock_armed = True  # REQ-BCM-06
        if self.autolock_armed and self.speed >= AUTOLOCK_SPEED and not self.doors_locked:
            self.doors_locked = True  # REQ-BCM-02
            self.autolock_active = True
            self.autolock_armed = False

    def _handle_door(self, frame: Frame) -> None:
        req = self.rx_door.decode(frame.data)["LockRequest"]
        if req == 1:  # LOCK - REQ-BCM-05
            self.doors_locked = True
        elif req == 2 and self.speed < UNLOCK_MAX_SPEED:  # UNLOCK - REQ-BCM-04
            self.doors_locked = False
            self.autolock_active = False
            self.autolock_armed = False

    # -- periodic ----------------------------------------------------------
    def tick(self, now_ms: int) -> None:
        # REQ-BCM-07 timeout monitoring (lock state is kept)
        reference = self.last_status_ms if self.last_status_ms is not None else 0
        if now_ms - reference > SPEED_TIMEOUT_MS:
            self.dtc["DTC_SpeedTimeout"] = 1

        if now_ms >= self._next_tx_ms:
            self._next_tx_ms += self.tx.cycle_ms
            data = self.tx.encode({
                "DoorsLocked": int(self.doors_locked),
                "AutoLockActive": int(self.autolock_active),
                **self.dtc,
                "BcmAliveCounter": self.tx_alive,
            })
            self.bus.send(self.tx.frame_id, data, self.name)
            self.tx_alive = (self.tx_alive + 1) % 16
