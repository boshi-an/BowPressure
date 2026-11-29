#!/usr/bin/env python3
"""Print live external force readings without connecting a bow."""

import argparse
from datetime import datetime
import sys
import time

from bowcal.calibration import force_address, open_force_gauge, positive_float, positive_int
from bowcal.force import DEFAULT_FORCE_GAUGE, FORCE_GAUGES


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    parser.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    parser.add_argument("--port", "--force-port", dest="port", help="force gauge serial port")
    parser.add_argument("--force-gauge", choices=FORCE_GAUGES, default=DEFAULT_FORCE_GAUGE,
                        help="external gauge model")
    parser.add_argument("--baud", "--force-baud", dest="baud", type=positive_int,
                        default=9600, help="serial baud rate (8N1)")
    parser.add_argument("--address", "--force-address", dest="address", type=int,
                        default=argparse.SUPPRESS, help="HP-50 Modbus address (default: 1)")
    parser.add_argument("--poll-hz", type=positive_float, default=10.0,
                        help="maximum display rate")
    parser.add_argument("--timeout", type=positive_float, default=1.0,
                        help="force reading timeout in seconds")
    args = parser.parse_args(argv)
    if not args.list_ports:
        if not args.port:
            parser.error("--port is required")
        try:
            args.address = force_address(args.force_gauge, args.baud, getattr(args, "address", None))
        except ValueError as exc:
            parser.error(str(exc))
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        print("Install dependencies: python -m pip install -r requirements.txt", file=sys.stderr)
        return 1
    try:
        if args.list_ports:
            for port in list_ports.comports():
                print(f"{port.device}\t{port.description}")
            return 0
        with open_force_gauge(serial, args.port, args.force_gauge, args.baud, args.address, args.timeout) as gauge:
            address = f", address {args.address}" if args.address is not None else ""
            print(f"Monitoring {args.force_gauge} on {args.port}, {args.baud} baud{address}. "
                  "Press Ctrl+C to stop.", flush=True)
            while True:
                started = time.monotonic()
                sample = gauge.read()
                timestamp = datetime.fromtimestamp(sample.response_unix_s).astimezone().isoformat(
                    timespec="milliseconds"
                )
                roundtrip_ms = sample.roundtrip_ms
                response = f"  response: {roundtrip_ms:.1f} ms" if roundtrip_ms is not None else ""
                print(f"{timestamp}  {sample.newtons:+.6f} N  "
                      f"(gauge: {sample.value:+.6f} {sample.unit}){response}", flush=True)
                time.sleep(max(0, 1 / args.poll_hz - (time.monotonic() - started)))
    except KeyboardInterrupt:
        print("\nForce monitor stopped.")
        return 130
    except (OSError, ValueError, serial.SerialException) as exc:
        print(f"Force monitor failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
