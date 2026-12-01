import pytest

from canlab import TestBench


@pytest.fixture
def bench():
    """Fresh bench, vehicle parked, bus running for 1 s so all nodes are online."""
    tb = TestBench()
    tb.set_gear("P")
    tb.set_speed(0)
    tb.wait(1000)
    return tb


def drive_to(bench, kmh, settle_ms=200):
    bench.set_gear("D")
    bench.set_speed(kmh)
    bench.wait(settle_ms)
