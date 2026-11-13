#!/usr/bin/env python3
"""Automated board bring-up check for a freshly assembled PulseSensor.

Checks, in order: firmware reply, USB detect, battery reading, IMU, sensor
rail, parallel-I2C scan, per-lane device IDs, optional motor jog and LEDs.

    python ps_bringup.py            # sensors only, motors untouched
    python ps_bringup.py --motors   # also jog each motor 2 x 150 ms at 30 %
"""
import argparse
import sys
import time

from pulsesensor import Device

results: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, info: str = ""):
    results.append((name, ok, info))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  ({info})" if info else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--motors", action="store_true", help="jog each motor briefly (mechanics must be free)")
    ap.add_argument("--freq", type=int, default=100000, help="parallel I2C clock for the test")
    args = ap.parse_args()

    with Device(args.port) as dev:
        r = dev.command("ver")
        check("firmware responds", r.ok, r.status)

        st = dev.command("status").kv()
        check("USB_PRESENT reads high", st.get("usb") == "1", f"usb={st.get('usb')}")
        check("sensor rail off at boot", st.get("rail") == "0")

        b = dev.command("bat").kv()
        mv = int(b.get("vbat_mv", 0))
        check("battery voltage plausible", 3000 <= mv <= 4350, f"{mv} mV, raw={b.get('raw')}")

        check("IMU detected", st.get("imu", "0x00") != "0x00", f"addr={st.get('imu')}")

        dev.command(f"i2c freq {args.freq}")
        dev.command("rail on")
        time.sleep(0.05)

        r = dev.command("scan", timeout=10)
        for ln in r.lines:
            print("   ", ln)
        check("parallel I2C scan", r.ok and int(r.kv().get("found", 0)) >= 2, r.status)

        r = dev.command("id", timeout=5)
        for ln in r.lines:
            print("   ", ln)
        check("all 9 LPS28DFW + 6 TMAG5273 + IMU IDs", r.ok and r.kv().get("errors") == "0", r.status)

        if args.motors:
            for m in "ABC":
                for duty in (30, -30):
                    dev.command(f"motor {m} {duty} 150")
                    time.sleep(0.3)
                dev.command(f"motor {m} coast")
                ok = input(f"    did motor {m} move both ways? [y/n] ").strip().lower() == "y"
                check(f"motor {m} both directions", ok)

        dev.command("rail off")

        for color in "gr":
            dev.command(f"led {color} blink 60")
            ok = input(f"    is the {'GREEN' if color == 'g' else 'RED'} LED blinking? [y/n] ").strip().lower() == "y"
            dev.command(f"led {color} off")
            check(f"LED {color.upper()}", ok)
        dev.command("led auto")

    failed = [n for n, ok, _ in results if not ok]
    print(f"\n{len(results) - len(failed)}/{len(results)} passed")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
