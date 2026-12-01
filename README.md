# CAN ECU Test Automation

Automated system tests for a simulated automotive ECU on a virtual CAN bus, written in Python with pytest.

The project reproduces a **HIL-style test workflow** in software:

```
 requirements ──► test cases ──► stimulus on CAN ──► ECU reaction ──► check CAN output ──► report
```

## What is inside

| Part | File | What it does |
|---|---|---|
| Network description | `config/network.json` | DBC-style definition of 3 CAN messages and their signals (ID, bit position, length, factor, offset, range, unit) |
| Signal codec | `canlab/codec.py` | Encodes physical values to CAN bytes and back (Intel byte order, scaling, range checks) |
| Virtual CAN bus | `canlab/bus.py` | Deterministic bus with simulated clock and trace export; the frame format mirrors python-can |
| Rest-bus simulation | `canlab/nodes.py` → `PowertrainSim` | Sends `VEHICLE_STATUS` every 50 ms, with **fault injection** (stop sending, freeze alive counter, corrupt values) |
| Device under test | `canlab/nodes.py` → `BodyControlECU` | Simplified Body Control Module: speed-dependent auto-lock + signal monitoring with DTCs |
| Test bench | `canlab/testbench.py` | HIL-like API: `set_speed()`, `request("UNLOCK")`, `wait()`, `signal()`, `cycle_times_ms()` |
| Tests | `tests/` | 23 automated tests, each traced to a requirement |

## CAN messages

| ID | Name | Sender | Cycle | Signals |
|---|---|---|---|---|
| 0x101 | VEHICLE_STATUS | PCM | 50 ms | VehicleSpeed, EngineRPM, GearPosition, AliveCounter |
| 0x210 | DOOR_COMMAND | Tester | event | LockRequest |
| 0x320 | BCM_STATUS | BCM | 100 ms | DoorsLocked, AutoLockActive, 3 DTC flags, BcmAliveCounter |

## Requirements and test coverage

| Requirement | Description | Test |
|---|---|---|
| REQ-BCM-01 | BCM_STATUS sent every 100 ms ±10 % | `test_req01_bcm_status_cycle_time` |
| REQ-BCM-02 | Auto-lock at ≥ 15 km/h | `test_req02_autolock_at_15_kmh` |
| REQ-BCM-03 | No auto-lock below 15 km/h (boundary values 0 / 5 / 10 / 14.99) | `test_req03_no_autolock_below_threshold` |
| REQ-BCM-04 | Unlock only below 3 km/h | `test_req04_unlock_rejected_while_driving`, `..._accepted_when_stopped` |
| REQ-BCM-05 | Lock request always accepted | `test_req05_lock_request_always_accepted` |
| REQ-BCM-06 | Auto-lock re-arms below 5 km/h | `test_req06_autolock_rearms_after_stop`, `test_req06_rearms_while_crawling` |
| REQ-BCM-07 | Missing speed signal > 500 ms → DTC, lock state kept | `test_req07_speed_timeout_sets_dtc_and_keeps_state` |
| REQ-BCM-08 | Implausible speed → DTC, value ignored | `test_req08_implausible_speed_is_ignored` |
| REQ-BCM-09 | 3 alive-counter errors → DTC | `test_req09_alive_counter_freeze` |
| REQ-BCM-10 | DTCs heal when the signal recovers | `test_req10_dtc_heals` (3 fault types) |
| REQ-BCM-11 | BCM alive counter increments mod 16 | `test_req11_bcm_alive_counter_increments` |

Test techniques used: **boundary value analysis**, **fault injection**, **timing / cycle-time checks**, **parametrised tests** and **requirement traceability**.

The tests were also checked against injected bugs: changing the auto-lock threshold or the timeout in the ECU makes the matching tests fail.

## Run it

```bash
pip install -r requirements.txt
python -m pytest -v                                  # run all tests
python -m pytest --junitxml=output/results.xml       # JUnit report for CI tools
python run_demo.py                                   # scenario + CAN trace in output/demo_trace.txt
```

Demo output:

```
t= 0.80s  speed= 10.00 km/h  locked=0  autolock=0  DTC=-   <- driving at 10 km/h
t= 1.10s  speed= 25.00 km/h  locked=1  autolock=1  DTC=-   <- accelerate to 25 km/h -> auto-lock
t= 1.30s  speed= 25.00 km/h  locked=1  autolock=1  DTC=-   <- driver presses UNLOCK while driving -> rejected
t= 2.50s  speed=  0.00 km/h  locked=0  autolock=0  DTC=['DTC_SpeedTimeout']   <- powertrain ECU stops sending
t= 2.80s  speed=  0.00 km/h  locked=0  autolock=0  DTC=-   <- communication restored -> DTC healed
```

Trace excerpt (`output/demo_trace.txt`):

```
  time[s]  ID     DLC  data                     (sender)
    0.001  0x101  [8]  00 00 80 0C 00 00 00 00  (PCM)
    0.051  0x101  [8]  00 00 80 0C 00 00 00 01  (PCM)
    0.100  0x320  [8]  00 00 00 00 00 00 00 00  (BCM)
```

## Why simulated time?

On a real HIL bench tests run in real time. Here the bus advances a simulated clock in 1 ms steps, so the whole suite runs in under a second and every result is reproducible. The frame structure (`arbitration_id`, `data`, `timestamp`) matches python-can's `can.Message`. Moving to a real or `vcan` interface would mean adding a bus adapter, without touching the tests.

## Possible next steps

- Adapter for `python-can` (SocketCAN / vcan) to run the same tests against a real interface
- Import of real `.dbc` files with `cantools`
- UDS diagnostic requests (read DTC, clear DTC)

## Note

The network, ECU and requirements are a fictional example built for learning and demonstration.

## Tech

Python 3.10+, pytest. No hardware needed.
