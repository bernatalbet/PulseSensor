#!/usr/bin/env python3
"""Interactive console for PulseSensor.

    python ps_term.py                 # auto-detect port, interactive
    python ps_term.py -c "rail on" -c id   # run commands and exit
"""
import argparse
import sys

from pulsesensor import Device


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port or tcp://pulsesensor.local (default: auto-detect VID 0x303A)")
    ap.add_argument("-c", "--cmd", action="append", help="command to run (repeatable)")
    ap.add_argument("-t", "--timeout", type=float, default=5.0)
    args = ap.parse_args()

    with Device(args.port) as dev:
        dev.on_async = lambda ln: print(f"  · {ln}")
        dev.on_lost = lambda why: print(f"connection lost: {why}")
        print(f"connected: {dev.port}")

        def run(line: str) -> bool:
            r = dev.command(line, timeout=args.timeout, check=False)
            for ln in r.lines:
                print(ln)
            print(("OK " if r.ok else "ERR ") + r.status)
            return r.ok

        if args.cmd:
            ok = all([run(c) for c in args.cmd])
            sys.exit(0 if ok else 1)

        print("type 'help', Ctrl+C to quit")
        try:
            while not dev.lost:
                line = input("> ").strip()
                if line:
                    run(line)
        except (KeyboardInterrupt, EOFError):
            print()


if __name__ == "__main__":
    main()
