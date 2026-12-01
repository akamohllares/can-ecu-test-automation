"""System tests for the Body Control Module (DUT), one test per requirement.

Each test follows the HIL pattern: precondition -> stimulus -> wait -> check CAN output.
"""
import pytest

from conftest import drive_to


# --- REQ-BCM-01 / REQ-BCM-11: communication -----------------------------------

def test_req01_bcm_status_cycle_time(bench):
    bench.wait(2000)
    cycles = bench.cycle_times_ms("BCM_STATUS", since_s=1.0)
    assert len(cycles) >= 15
    assert all(90 <= c <= 110 for c in cycles), f"cycle times out of tolerance: {cycles}"


def test_req11_bcm_alive_counter_increments(bench):
    frames = bench.frames("BCM_STATUS")
    counters = [bench.net["BCM_STATUS"].decode(f.data)["BcmAliveCounter"] for f in frames]
    assert all(b == (a + 1) % 16 for a, b in zip(counters, counters[1:]))


# --- REQ-BCM-02 / 03: auto-lock -------------------------------------------------

def test_req02_autolock_at_15_kmh(bench):
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 0
    drive_to(bench, 15)
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 1
    assert bench.signal("BCM_STATUS", "AutoLockActive") == 1


@pytest.mark.parametrize("speed", [0, 5, 10, 14.99])
def test_req03_no_autolock_below_threshold(bench, speed):
    drive_to(bench, speed)
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 0


# --- REQ-BCM-04 / 05: driver requests --------------------------------------------

def test_req04_unlock_rejected_while_driving(bench):
    drive_to(bench, 50)
    bench.request("UNLOCK")
    bench.wait(200)
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 1


def test_req04_unlock_accepted_when_stopped(bench):
    drive_to(bench, 50)
    drive_to(bench, 0)
    bench.request("UNLOCK")
    bench.wait(200)
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 0


def test_req05_lock_request_always_accepted(bench):
    bench.request("LOCK")
    bench.wait(200)
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 1
    assert bench.signal("BCM_STATUS", "AutoLockActive") == 0


# --- REQ-BCM-06: re-arm ------------------------------------------------------------

def test_req06_autolock_rearms_after_stop(bench):
    drive_to(bench, 30)
    drive_to(bench, 0)
    bench.request("UNLOCK")
    bench.wait(200)
    drive_to(bench, 30)
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 1


def test_req06_rearms_while_crawling(bench):
    drive_to(bench, 30)
    drive_to(bench, 2)          # slow enough to unlock...
    bench.request("UNLOCK")
    bench.wait(200)
    drive_to(bench, 2.5)        # ...stays below 5 km/h: re-armed
    drive_to(bench, 20)
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 1


# --- REQ-BCM-07..10: diagnostics / fault injection ------------------------------------

def test_req07_speed_timeout_sets_dtc_and_keeps_state(bench):
    drive_to(bench, 40)
    bench.pcm.transmitting = False
    bench.wait(400)
    assert bench.signal("BCM_STATUS", "DTC_SpeedTimeout") == 0   # not yet
    bench.wait(300)
    assert bench.signal("BCM_STATUS", "DTC_SpeedTimeout") == 1
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 1


def test_req08_implausible_speed_is_ignored(bench):
    bench.pcm.raw_speed_override = 0xFFFF   # 655.35 km/h, outside 0..300
    bench.wait(200)
    assert bench.signal("BCM_STATUS", "DTC_SpeedImplausible") == 1
    assert bench.signal("BCM_STATUS", "DoorsLocked") == 0   # no lock on garbage data


def test_req09_alive_counter_freeze(bench):
    bench.pcm.freeze_alive = True
    bench.wait(100)   # 2 bad frames
    assert bench.signal("BCM_STATUS", "DTC_AliveCounter") == 0
    bench.wait(200)
    assert bench.signal("BCM_STATUS", "DTC_AliveCounter") == 1


@pytest.mark.parametrize("fault", ["timeout", "implausible", "alive"])
def test_req10_dtc_heals(bench, fault):
    dtc = {"timeout": "DTC_SpeedTimeout", "implausible": "DTC_SpeedImplausible", "alive": "DTC_AliveCounter"}[fault]
    if fault == "timeout":
        bench.pcm.transmitting = False
    elif fault == "implausible":
        bench.pcm.raw_speed_override = 0xFFFF
    else:
        bench.pcm.freeze_alive = True
    bench.wait(800)
    assert bench.signal("BCM_STATUS", dtc) == 1

    bench.pcm.transmitting = True
    bench.pcm.raw_speed_override = None
    bench.pcm.freeze_alive = False
    bench.wait(300)
    assert bench.signal("BCM_STATUS", dtc) == 0
