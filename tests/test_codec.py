"""Unit tests for the signal codec (encode/decode against the network description)."""
import pytest

from canlab import Network, SignalRangeError
from canlab.testbench import DEFAULT_NETWORK

NET = Network.from_json(DEFAULT_NETWORK)


def test_roundtrip_physical_values():
    msg = NET["VEHICLE_STATUS"]
    values = {"VehicleSpeed": 123.45, "EngineRPM": 2500.25, "GearPosition": 3, "AliveCounter": 7}
    decoded = msg.decode(msg.encode(values))
    assert decoded["VehicleSpeed"] == pytest.approx(123.45)
    assert decoded["EngineRPM"] == pytest.approx(2500.25)
    assert decoded["GearPosition"] == 3
    assert decoded["AliveCounter"] == 7


def test_known_byte_layout():
    # 100 km/h -> raw 10000 = 0x2710, little-endian -> bytes 10 27
    data = NET["VEHICLE_STATUS"].encode({"VehicleSpeed": 100})
    assert data[:2] == bytes([0x10, 0x27])
    assert len(data) == 8


def test_out_of_range_value_is_rejected():
    with pytest.raises(SignalRangeError):
        NET["VEHICLE_STATUS"].encode({"VehicleSpeed": 350})


def test_raw_injection_bypasses_range_check():
    msg = NET["VEHICLE_STATUS"]
    data = msg.encode({}, raw={"VehicleSpeed": 0xFFFF})
    assert msg.decode_raw(data)["VehicleSpeed"] == 0xFFFF


def test_lookup_by_id():
    assert NET.by_id(0x320).name == "BCM_STATUS"
    assert NET.by_id(0x7FF) is None
