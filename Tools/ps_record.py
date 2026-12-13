#!/usr/bin/env python3
"""Record the raw stream to CSV (raw units; scale factors go in a .scale.txt next to it).

    python ps_record.py out.csv            # until Ctrl+C
    python ps_record.py out.csv -s 30      # 30 seconds
    python ps_record.py out.csv --div 2    # 100 Hz
"""
import argparse
import csv
import time

from pulsesensor import Device


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--port", help="COM port or tcp://pulsesensor.local (default: USB auto-detect)")
    ap.add_argument("-s", "--seconds", type=float, default=0)
    ap.add_argument("--div", type=int, default=1)
    args = ap.parse_args()

    n = {"rows": 0, "flagged": 0, "gaps": 0}
    last = {"seq": None}
    with Device(args.port) as dev, open(args.csv, "w", newline="") as f:
        w = None

        def on_sample(s):
            nonlocal w
            if w is None:
                w = csv.writer(f)
                w.writerow(dev.header)
            w.writerow(s.values())
            n["rows"] += 1
            n["flagged"] += s.flags != 0
            if last["seq"] is not None and s["seq"] != last["seq"] + args.div:
                n["gaps"] += 1
            last["seq"] = s["seq"]

        dev.on_sample = on_sample
        dev.command(f"stream on {args.div}")
        with open(args.csv.rsplit(".", 1)[0] + ".scale.txt", "w") as sf:
            time.sleep(0.2)
            sf.write(" ".join(f"{k}={v:g}" for k, v in dev.scale.items()) + "\n")
            sf.write(f"pressure_zero_set={int(dev.zero_set)} "
                     + " ".join(f"zero_{k}={v:.3f}" for k, v in dev.zero.items()) + "\n")
        t0 = time.monotonic()
        try:
            while not dev.lost and (not args.seconds or time.monotonic() - t0 < args.seconds):
                time.sleep(0.5)
                print(f"\r{n['rows']} rows, {n['flagged']} flagged, {n['gaps']} gaps", end="", flush=True)
        except KeyboardInterrupt:
            pass
        if dev.lost:
            raise SystemExit(f"\nconnection lost: {dev.lost} (rows so far are saved)")
        dev.command("stream off", check=False)
        print(f"\n{dev.command('sense stats').status}")


if __name__ == "__main__":
    main()
