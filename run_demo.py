"""
Demo driver: drives the Stewart platform through either
  - a safe sine-wave test pattern (no simulator needed), or
  - live pose data from Microsoft Flight Simulator via SimConnect.

Ties together stewart_ik.py (the math) and mbox_protocol.py (the transport).
Run with --dry-run to print packets instead of sending UDP - safe when the
platform/controller isn't reachable (e.g. during cosmetic rework).
"""
import argparse
import math
import time

from stewart_ik import strut_extensions_mm
from mbox_protocol import ControllerLink


def sine_demo(link, duration_s=20.0, hz=20.0):
    print("Running sine-wave demo pattern (Ctrl+C to stop)...")
    t0 = time.time()
    period = 1.0 / hz
    while time.time() - t0 < duration_s:
        t = time.time() - t0
        roll = 8.0 * math.sin(t * 0.7)
        pitch = 6.0 * math.sin(t * 0.5 + 1.0)
        heave = 15.0 * math.sin(t * 0.9)
        ext = strut_extensions_mm(0, 0, heave, roll, pitch, 0)
        link.send(ext)
        time.sleep(period)


def simconnect_live(link, hz=20.0):
    try:
        from SimConnect import SimConnect, AircraftRequests
    except ImportError:
        raise SystemExit(
            "Live mode needs the 'SimConnect' package (pip install SimConnect) "
            "and MSFS running. Use the default demo mode for an offline test instead."
        )
    sm = SimConnect()
    aq = AircraftRequests(sm, _time=200)
    print("Reading live MSFS telemetry via SimConnect (Ctrl+C to stop)...")
    period = 1.0 / hz
    try:
        while True:
            roll = aq.get("PLANE_BANK_DEGREES") or 0.0
            pitch = aq.get("PLANE_PITCH_DEGREES") or 0.0
            ext = strut_extensions_mm(0, 0, 0, roll, pitch, 0)
            link.send(ext)
            time.sleep(period)
    except KeyboardInterrupt:
        pass


def main():
    parser = argparse.ArgumentParser(description="Stewart platform IK demo driver")
    parser.add_argument("--dry-run", action="store_true",
                         help="print packets instead of sending UDP (use when the "
                              "controller isn't reachable)")
    parser.add_argument("--live", action="store_true",
                         help="read live pose from MSFS via SimConnect instead of the demo pattern")
    parser.add_argument("--duration", type=float, default=20.0,
                         help="demo pattern duration in seconds")
    args = parser.parse_args()

    link = ControllerLink(dry_run=args.dry_run)
    try:
        if args.live:
            simconnect_live(link)
        else:
            sine_demo(link, duration_s=args.duration)
    finally:
        link.close()


if __name__ == "__main__":
    main()
