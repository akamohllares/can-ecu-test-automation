"""Drive a short scenario on the virtual bus and export a CAN trace.

    python run_demo.py            -> prints the scenario and writes output/demo_trace.txt
"""
from pathlib import Path

from canlab import TestBench


def show(tb: TestBench, step: str) -> None:
    s = tb.last("BCM_STATUS")
    dtcs = [k for k in ("DTC_SpeedTimeout", "DTC_SpeedImplausible", "DTC_AliveCounter") if s[k]]
    print(f"t={tb.bus.now_ms / 1000:5.2f}s  speed={tb.dut.speed:6.2f} km/h  "
          f"locked={s['DoorsLocked']}  autolock={s['AutoLockActive']}  DTC={dtcs or '-'}   <- {step}")


def main() -> None:
    tb = TestBench()
    tb.wait(500);                                       show(tb, "vehicle parked")
    tb.set_gear("D"); tb.set_speed(10); tb.wait(300);   show(tb, "driving at 10 km/h")
    tb.set_speed(25); tb.wait(300);                     show(tb, "accelerate to 25 km/h -> auto-lock")
    tb.request("UNLOCK"); tb.wait(200);                 show(tb, "driver presses UNLOCK while driving -> rejected")
    tb.set_speed(0); tb.wait(300); tb.set_gear("P")
    tb.request("UNLOCK"); tb.wait(200);                 show(tb, "stopped, UNLOCK -> accepted")
    tb.pcm.transmitting = False; tb.wait(700);          show(tb, "powertrain ECU stops sending -> timeout DTC")
    tb.pcm.transmitting = True; tb.wait(300);           show(tb, "communication restored -> DTC healed")

    out = Path("output"); out.mkdir(exist_ok=True)
    tb.bus.export_trace(out / "demo_trace.txt")
    print(f"\n{len(tb.bus.trace)} frames written to {out / 'demo_trace.txt'}")


if __name__ == "__main__":
    main()
