"""Operator-guided bow calibration and fixed-position force recordings."""

from __future__ import annotations

import argparse
from contextlib import ExitStack, contextmanager
import csv
from datetime import datetime, timezone
import errno
from itertools import count
import json
import math
from pathlib import Path
import sys
import time

from .bow import BowStream
from .force import DEFAULT_FORCE_GAUGE, FORCE_GAUGES, RS_PRO_1113689, ForceGauge, RSProGauge


POSITIONS = tuple((5 + 10 * i) / 100 for i in range(10))
FIELDS = (
    "position_index", "sample_index", "distance_fraction", "distance_m",
    "fullbridge_raw24", "fullbridge_mv", "force_N", "force_value", "force_unit",
    "force_unit_code", "bow_seq", "bow_epoch", "bow_mcu_read_us",
    "bow_conversion_start_us", "bow_ready_after_us", "bow_status_hex", "bow_gain",
    "avdd_v", "bow_received_unix_s", "bow_received_monotonic_s",
    "force_response_unix_s", "force_request_monotonic_s", "force_response_monotonic_s",
    "pair_skew_ms", "force_roundtrip_ms", "bow_packet_hex",
    "force_request_hex", "force_response_hex",
)
BRIDGE_PAIR_FIELDS = (
    "position_cm", "halfbridge_raw24", "halfbridge_mv", "halfbridge_seq",
    "halfbridge_mcu_read_us", "halfbridge_conversion_start_us", "halfbridge_ready_after_us",
    "halfbridge_status_hex", "halfbridge_gain", "halfbridge_received_unix_s",
    "halfbridge_received_monotonic_s", "halfbridge_packet_hex",
    "bridge_pair_received_monotonic_s", "bridge_read_gap_us",
)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


class Recording:
    """Create new files exclusively; preserve accepted rows on abort or error."""

    def __init__(self, output: Path, settings: dict, *, positions=POSITIONS, paired=False,
                 single_position=False):
        self.output = output
        self.metadata_path = output.with_suffix(".json")
        self.positions = tuple(positions)
        self.paired = paired
        self.single_position = single_position
        bow_time = "mean H/F host receipt" if paired else "bow host receipt"
        force_time = ("force frame receipt" if settings.get("force_gauge") == RS_PRO_1113689
                      else "force request/response midpoint")
        self.metadata = {
            "schema_version": 2 if paired else 1,
            "started_utc": utc_now(),
            "status": "running",
            "settings": settings,
            "distance_fractions": self.positions,
            "positions_completed": [],
            "pairs_recorded": 0,
            "pairing": f"Nearest {bow_time} to {force_time}",
        }
        self._stack = ExitStack()

    def check_destination(self):
        if self.output.suffix.lower() != ".csv":
            raise ValueError("Output must have a .csv extension")
        paths = (self.output, self.metadata_path)
        if self.single_position:
            paths += (self.output.with_name(f"{self.output.stem}-response.png"),)
        for path in paths:
            if path.exists():
                raise FileExistsError(f"Refusing to overwrite {path}")

    def __enter__(self):
        self.check_destination()
        self.output.parent.mkdir(parents=True, exist_ok=True)
        try:
            self.csv_file = self._stack.enter_context(
                self.output.open("x", newline="", encoding="utf-8")
            )
            self.json_file = self._stack.enter_context(
                self.metadata_path.open("x", encoding="utf-8")
            )
            fields = FIELDS + BRIDGE_PAIR_FIELDS if self.paired else FIELDS
            self.writer = csv.DictWriter(self.csv_file, fieldnames=fields)
            self.writer.writeheader()
            self.csv_file.flush()
            self.checkpoint()
        except BaseException:
            self._stack.close()
            raise
        return self

    def append(self, row: dict):
        self.writer.writerow(row)
        self.csv_file.flush()
        self.metadata["pairs_recorded"] += 1

    def checkpoint(self):
        self.json_file.seek(0)
        json.dump(self.metadata, self.json_file, indent=2, allow_nan=False)
        self.json_file.write("\n")
        self.json_file.truncate()
        self.json_file.flush()

    def __exit__(self, exc_type, exc, tb):
        try:
            if exc_type:
                self.metadata["status"] = (
                    "aborted" if issubclass(exc_type, (KeyboardInterrupt, EOFError)) else "failed"
                )
                self.metadata["error"] = str(exc) or exc_type.__name__
            elif len(self.metadata["positions_completed"]) == len(self.positions):
                self.metadata["status"] = "complete"
            else:
                self.metadata["status"] = "incomplete"
            self.metadata["finished_utc"] = utc_now()
            self.checkpoint()
        finally:
            self._stack.close()


def run_sequence(bow, gauge, recording: Recording, args, *, prompt=input, report=print):
    """At each position, prompt, settle, then record N fresh force/bow pairs."""
    previous_bow = None
    try:
        for position_index, fraction in enumerate(recording.positions, start=1):
            if recording.single_position:
                distance_m = 0.0
                instruction = "Press Enter to start recording (q to stop): "
            else:
                distance_m = fraction * args.bow_length_m
                report(f"\nPosition {position_index}/{len(recording.positions)}.")
                instruction = (f"Place the contact point {distance_m * 100:.2f} cm from the frog "
                               f"({fraction:.0%} of the usable hair length), then press Enter to record (q to stop): ")
            while True:
                answer = prompt(instruction)
                if answer.strip().lower() == "q":
                    raise KeyboardInterrupt("Stopped by operator")
                if not answer.strip():
                    break
            report(f"Settling for {args.settle_s:g} s...")
            time.sleep(args.settle_s)
            since = time.monotonic()
            limit = args.samples_per_position
            force_min, force_max = math.inf, -math.inf
            motion = "" if recording.single_position else " at this fixed position"
            report(f"Recording: slowly increase and decrease force{motion}.")
            if limit is None:
                report("Press Ctrl+C to stop and save.")
            sample_indices = count(1) if limit is None else range(1, limit + 1)
            for sample_index in sample_indices:
                cycle_started = time.monotonic()
                force = gauge.read()
                roundtrip_ms = force.roundtrip_ms
                if roundtrip_ms is not None and roundtrip_ms > args.max_roundtrip_ms:
                    raise TimeoutError(
                        f"Force roundtrip {roundtrip_ms:.1f} ms exceeds {args.max_roundtrip_ms:g} ms"
                    )
                matched = bow.nearest(force.midpoint, since=since,
                                      max_skew=args.max_skew_ms / 1000, timeout=args.timeout)
                sample = matched.full if recording.paired else matched
                identity = (sample.epoch, sample.seq)
                if identity == previous_bow:
                    raise TimeoutError("Bow sample would be reused; check stream or lower --poll-hz")
                previous_bow = identity
                skew_ms = (matched.received_monotonic_s - force.midpoint) * 1000
                row = dict(
                    position_index=position_index, sample_index=sample_index,
                    distance_fraction=fraction if recording.single_position else f"{fraction:.2f}",
                    distance_m=distance_m,
                    fullbridge_raw24=sample.raw24, fullbridge_mv=sample.millivolts(args.avdd),
                    force_N=force.newtons, force_value=force.value,
                    force_unit=force.unit, force_unit_code=force.unit_code,
                    bow_seq=sample.seq, bow_epoch=sample.epoch,
                    bow_mcu_read_us=sample.mcu_read_us,
                    bow_conversion_start_us=sample.conversion_start_us,
                    bow_ready_after_us=sample.ready_after_us,
                    bow_status_hex=f"0x{sample.status:04X}", bow_gain=sample.gain,
                    avdd_v=args.avdd, bow_received_unix_s=sample.received_unix_s,
                    bow_received_monotonic_s=sample.received_monotonic_s,
                    force_response_unix_s=force.response_unix_s,
                    force_request_monotonic_s=force.request_monotonic_s,
                    force_response_monotonic_s=force.response_monotonic_s,
                    pair_skew_ms=skew_ms, force_roundtrip_ms=roundtrip_ms,
                    bow_packet_hex=sample.packet_hex, force_request_hex=force.request_hex,
                    force_response_hex=force.response_hex,
                )
                bridge_reading = f"bridge={sample.raw24:+d} counts ({row['fullbridge_mv']:+.6f} mV)"
                if recording.paired:
                    half = matched.half
                    row.update(
                        position_cm=distance_m * 100,
                        halfbridge_raw24=half.raw24, halfbridge_mv=half.millivolts(args.avdd),
                        halfbridge_seq=half.seq, halfbridge_mcu_read_us=half.mcu_read_us,
                        halfbridge_conversion_start_us=half.conversion_start_us,
                        halfbridge_ready_after_us=half.ready_after_us,
                        halfbridge_status_hex=f"0x{half.status:04X}", halfbridge_gain=half.gain,
                        halfbridge_received_unix_s=half.received_unix_s,
                        halfbridge_received_monotonic_s=half.received_monotonic_s,
                        halfbridge_packet_hex=half.packet_hex,
                        bridge_pair_received_monotonic_s=matched.received_monotonic_s,
                        bridge_read_gap_us=(sample.mcu_read_us - half.mcu_read_us) & 0xffffffff,
                    )
                    bridge_reading = f"H={row['halfbridge_mv']:+.6f} mV, F={row['fullbridge_mv']:+.6f} mV"
                recording.append(row)
                force_min = min(force_min, force.newtons)
                force_max = max(force_max, force.newtons)
                if sample_index == 1 or sample_index % 10 == 0 or sample_index == limit:
                    progress = str(sample_index) if limit is None else f"{sample_index}/{limit}"
                    report(f"  {progress}: "
                           f"Force={force.newtons:+.5f} N, {bridge_reading}, skew={skew_ms:+.1f} ms")
                if sample_index != limit:
                    time.sleep(max(0, 1 / args.poll_hz - (time.monotonic() - cycle_started)))
            recording.metadata["positions_completed"].append(fraction)
            recording.metadata["bow_diagnostics"] = bow.diagnostics()
            recording.checkpoint()
            report(f"Saved {sample_index} pairs; force range {force_min:+.5f} to {force_max:+.5f} N.")
    finally:
        recording.metadata["bow_diagnostics"] = bow.diagnostics()


def positive_float(text: str) -> float:
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("must be a finite positive number")
    return value


def nonnegative_float(text: str) -> float:
    value = float(text)
    if not math.isfinite(value) or value < 0:
        raise argparse.ArgumentTypeError("must be a finite nonnegative number")
    return value


def positive_int(text: str) -> int:
    value = int(text)
    if value <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return value


def force_address(gauge, baud, address):
    if gauge == RS_PRO_1113689:
        if baud != 9600:
            raise ValueError("RS PRO 111-3689 uses 9600 baud")
        if address is not None:
            raise ValueError("--force-address applies to the HP-50 only")
        return None
    if address is None:
        return 1
    if not 1 <= address <= 255:
        raise ValueError("--force-address must be 1..255")
    return address


def parse_args(argv=None, *, single_position=False):
    description = ("Record both bow bridges and external force in a single run."
                   if single_position else "Run the guided ten-position calibration for both bow bridges.")
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    parser.add_argument("--bow-port", help="Bow-v2/v3 USB-TTL serial port")
    parser.add_argument("--force-port", help="force gauge serial port")
    parser.add_argument("--force-gauge", choices=FORCE_GAUGES,
                        default=RS_PRO_1113689 if single_position else DEFAULT_FORCE_GAUGE,
                        help="external gauge model (default: %(default)s)")
    parser.add_argument("--bow-baud", type=positive_int, default=3000000)
    parser.add_argument("--force-baud", type=positive_int, default=9600)
    parser.add_argument("--force-address", type=int, help="HP-50 Modbus address (default: 1)")
    parser.add_argument("--samples" if single_position else "--samples-per-position",
                        dest="samples_per_position", type=positive_int,
                        default=None if single_position else 100, metavar="N",
                        help="stop after N readings (default: record until Ctrl+C)" if single_position else
                             "force readings to pair per position (default: %(default)s)")
    parser.add_argument("--poll-hz", type=positive_float, default=10.0,
                        help="maximum pair rate (default: 10)")
    parser.add_argument("--settle-s", type=nonnegative_float, default=1.0)
    parser.add_argument("--timeout", type=positive_float, default=1.0)
    parser.add_argument("--max-skew-ms", type=positive_float, default=50.0)
    parser.add_argument("--max-roundtrip-ms", type=positive_float, default=250.0,
                        help="maximum HP-50 Modbus round-trip time")
    if not single_position:
        parser.add_argument("--bow-length-m", type=positive_float, default=0.61,
                            help="usable frog-to-tip hair length in metres (default: %(default)s)")
    parser.add_argument("--avdd", type=positive_float, default=3.3,
                        help="assumed/measured ADC AVDD for mV conversion (default: 3.3)")
    prefix = "bridge-force-" if single_position else "calibration-"
    parser.add_argument("--output", type=Path, default=Path("recordings") / (
        prefix + datetime.now().strftime("%Y%m%d-%H%M%S-%f") + ".csv"
    ))
    args = parser.parse_args(argv)
    if args.list_ports:
        return args
    if not args.bow_port or not args.force_port:
        parser.error("--bow-port and --force-port are required")
    if Path(args.bow_port).resolve() == Path(args.force_port).resolve():
        parser.error("bow and force sensor must use different serial ports")
    try:
        args.force_address = force_address(args.force_gauge, args.force_baud, args.force_address)
    except ValueError as exc:
        parser.error(str(exc))
    if not 2.7 <= args.avdd <= 3.6:
        parser.error("--avdd must be 2.7..3.6 V, matching Bow-v2/v3")
    if args.output.suffix.lower() != ".csv":
        parser.error("--output must have a .csv extension")
    return args


def open_serial(serial_module, name, baud, timeout, *, dtr=False):
    # Set the intended control-line state before opening.
    port = serial_module.Serial(port=None, baudrate=baud, bytesize=8, parity="N",
                                stopbits=1, timeout=0.05, write_timeout=timeout,
                                xonxoff=False, rtscts=False, dsrdtr=False)
    port.dtr, port.rts = dtr, False
    port.port = name
    port.open()
    return port


@contextmanager
def open_force_gauge(serial_module, name, gauge, baud, address, timeout):
    is_rs_pro = gauge == RS_PRO_1113689
    # The RS PRO serial lead uses DTR. Keep the original HP-50 signals unchanged.
    with open_serial(serial_module, name, baud, timeout, dtr=is_rs_pro) as port:
        if is_rs_pro:
            yield RSProGauge(port, timeout)
        else:
            yield ForceGauge(port, address, timeout)


def main(argv=None, *, single_position=False) -> int:
    args = parse_args(argv, single_position=single_position)
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        print("Install dependencies: python -m pip install -r requirements.txt", file=sys.stderr)
        return 1
    if args.list_ports:
        for port in list_ports.comports():
            print(f"{port.device}\t{port.description}")
        return 0
    settings = {key: str(value) if isinstance(value, Path) else value
                for key, value in vars(args).items()}
    if single_position:
        settings.update(position_cm=0.0, position_is_placeholder=True)
    positions = (0.0,) if single_position else POSITIONS
    recording = Recording(args.output, settings, positions=positions, paired=True,
                          single_position=single_position)
    saving = False
    result = 0
    try:
        recording.check_destination()
        with ExitStack() as stack:
            bow_port = stack.enter_context(open_serial(serial, args.bow_port, args.bow_baud, args.timeout))
            gauge = stack.enter_context(open_force_gauge(serial, args.force_port, args.force_gauge,
                                                         args.force_baud, args.force_address, args.timeout))
            bow = stack.enter_context(BowStream(bow_port, paired=True))
            mode = "normal measurement mode" if args.force_gauge == RS_PRO_1113689 else "live/track mode"
            print(f"Use {mode} on the force gauge, zero it unloaded, and keep bow tension fixed.")
            now = time.monotonic()
            bow.nearest(now, since=now, max_skew=args.timeout, timeout=args.timeout)
            preview = gauge.read()
            print(f"Sensors connected. External force: {preview.newtons:+.5f} N ({preview.unit}).")
            stack.enter_context(recording)
            saving = True
            print(f"Output file is {args.output.resolve()}")
            if not single_position:
                print(f"Using {args.bow_length_m * 100:g} cm of usable bow hair. Measure positions from the frog.")
            try:
                run_sequence(bow, gauge, recording, args)
            except KeyboardInterrupt:
                if not (single_position and args.samples_per_position is None and
                        recording.metadata["pairs_recorded"]):
                    raise
                recording.metadata["positions_completed"].append(positions[0])
                recording.metadata["stop_reason"] = "operator"
                print("\nRecording stopped.")
    except (KeyboardInterrupt, EOFError):
        message = f"Accepted pairs remain in {args.output}." if saving else "Stopped before opening the output."
        print(f"\nCalibration stopped. {message}", file=sys.stderr)
        result = 130
    except (OSError, ValueError, RuntimeError, serial.SerialException) as exc:
        print(f"Calibration failed: {exc}", file=sys.stderr)
        if saving:
            print("Any accepted pairs remain saved. Use a new output filename to restart.", file=sys.stderr)
        elif isinstance(exc, OSError) and exc.errno == errno.EBUSY:
            print("Close the recorder or monitor using the serial port, then retry the same command.",
                  file=sys.stderr)
        result = 1
    count = recording.metadata["pairs_recorded"]
    if result == 0:
        if single_position:
            print(f"Saved {count} paired readings to {args.output}.")
        else:
            print(f"Completed all {len(POSITIONS)} positions; saved {count} pairs to {args.output}.")
    if single_position and count:
        try:
            from .bridge_plot import plot_bridge_force
            plot_path = plot_bridge_force(args.output)
            print(f"Saved bridge response plot to {plot_path}.")
        except (ImportError, OSError, ValueError, RuntimeError) as exc:
            print(f"Could not create the response plot: {exc}. The readings remain in {args.output}.",
                  file=sys.stderr)
            result = result or 1
    return result
