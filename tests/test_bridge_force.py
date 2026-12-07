from contextlib import nullcontext, redirect_stderr, redirect_stdout
import csv
from io import StringIO
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from bowcal.bow import BowDecoder, BowStream
from bowcal.calibration import FIELDS
from bowcal.force import ForceSample
from calibrate import main as calibrate_main
from record_bridge_force import main
from test_calibration import ForcePort, bow_packet


class BridgePairTests(unittest.TestCase):
    def test_pair_spans_host_reads_and_counter_wrap(self):
        decoder = BowDecoder(paired=True)
        half = bow_packet(raw=500000, channel=0, seq=0xffffffff, us=0xffffffff - 249)
        full = bow_packet(raw=-170000, seq=0, us=250)
        self.assertEqual(decoder.feed(half + full[:13], received_monotonic_s=1.0), [])
        pair, = decoder.feed(full[13:], received_monotonic_s=1.02)
        self.assertEqual((pair.half.raw24, pair.full.raw24), (500000, -170000))
        self.assertAlmostEqual(pair.received_monotonic_s, 1.01)

        stream = BowStream(None, paired=True)
        stream.samples.append(pair)
        self.assertIs(stream.nearest(1.005, since=1.0, max_skew=.03, timeout=.01), pair)
        with self.assertRaises(TimeoutError):
            stream.nearest(1.005, since=1.001, max_skew=.03, timeout=.01)
        with self.assertRaisesRegex(TimeoutError, "skew"):
            stream.nearest(1.005, since=1.0, max_skew=.01, timeout=.01)

    def test_rejects_faulted_half_or_nonadjacent_conversion(self):
        for status, full_seq, full_us in ((0xFD60, 1, 1500), (0xFF60, 3, 1500), (0xFF60, 1, 2000)):
            with self.subTest(status=status, full_seq=full_seq, full_us=full_us):
                decoder = BowDecoder(paired=True)
                half = bow_packet(channel=0, seq=0, us=1000, status=status)
                full = bow_packet(seq=full_seq, us=full_us)
                self.assertEqual(decoder.feed(half + full), [])


class SimulatedBowPort:
    in_waiting = 32

    def __init__(self):
        self.seq = 0

    def reset_input_buffer(self):
        pass

    def read(self, size):
        time.sleep(.002)
        seq = self.seq
        self.seq += 1
        return bow_packet(raw=-170000 if seq % 2 else 500000, channel=seq % 2,
                          seq=seq, us=1000 + seq * 500)


class SimulatedGauge:
    def __init__(self, readings):
        self.readings = iter(readings)

    def read(self):
        value = next(self.readings, None)
        if value is None:
            raise TimeoutError("Force gauge unplugged")
        time.sleep(.012)
        return ForceSample(value, 59, "N", value, None, time.monotonic(), time.time(), "", "")


class BridgeForceRecordingTests(unittest.TestCase):
    def run_recording(self, output, readings, *options):
        argv = ["--bow-port", "bow", "--force-port", "force",
                "--output", str(output), "--settle-s", "0", *options]
        captured = StringIO()
        with (patch("sys.stdin", StringIO("\n")), redirect_stdout(captured), redirect_stderr(captured),
              patch("bowcal.calibration.open_serial", return_value=nullcontext(SimulatedBowPort())),
              patch("bowcal.calibration.open_force_gauge", return_value=nullcontext(SimulatedGauge(readings)))):
            status = main(argv)
        terminal = captured.getvalue()
        self.assertEqual(terminal.count("Press Enter to start recording (q to stop): "), 1)
        self.assertNotIn("from the frog", terminal.lower())
        with output.open(newline="") as handle:
            rows = list(csv.DictReader(handle))
        return status, rows, json.loads(output.with_suffix(".json").read_text())

    def test_one_prompt_saves_both_bridges_and_response_plot(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "response.csv"
            status, rows, meta = self.run_recording(output, [0.0, -0.5, 1.2, -0.3], "--samples", "3")
            self.assertEqual(status, 0)
            self.assertEqual(meta["status"], "complete")
            self.assertEqual(meta["settings"]["samples_per_position"], 3)
            self.assertEqual(meta["settings"]["force_gauge"], "rspro-1113689")
            self.assertIs(meta["settings"]["position_is_placeholder"], True)
            self.assertEqual(meta["positions_completed"], [0.0])
            self.assertEqual([float(row["force_N"]) for row in rows], [-.5, 1.2, -.3])
            for row in rows:
                self.assertEqual((int(row["halfbridge_raw24"]), int(row["fullbridge_raw24"])), (500000, -170000))
                self.assertEqual(int(row["bow_seq"]) - int(row["halfbridge_seq"]), 1)
                self.assertEqual(int(row["bridge_read_gap_us"]), 500)
                self.assertEqual(float(row["distance_m"]), 0.0)
                self.assertEqual(float(row["distance_fraction"]), 0.0)
                self.assertEqual(float(row["position_cm"]), 0.0)
            png = output.with_name("response-response.png")
            self.assertTrue(png.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))

    def test_operator_interrupt_finishes_uncapped_recording_and_plot(self):
        force_values = [index / 10 for index in range(1, 106)]

        def readings():
            yield 0.0  # Sensor preflight.
            yield from force_values
            raise KeyboardInterrupt

        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "continuous.csv"
            status, rows, meta = self.run_recording(output, readings(), "--poll-hz", "1000")
            self.assertEqual(status, 0)
            self.assertEqual(meta["status"], "complete")
            self.assertEqual(meta["stop_reason"], "operator")
            self.assertIsNone(meta["settings"]["samples_per_position"])
            self.assertEqual(meta["pairs_recorded"], len(force_values))
            self.assertEqual([float(row["force_N"]) for row in rows], force_values)
            self.assertEqual(len({row["bow_seq"] for row in rows}), len(force_values))
            png = output.with_name("continuous-response.png")
            self.assertTrue(png.read_bytes().startswith(b"\x89PNG\r\n\x1a\n"))

    def test_gauge_failure_keeps_partial_recording_and_plot(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "partial.csv"
            status, rows, meta = self.run_recording(output, [0.0, -0.5], "--samples", "3")
            self.assertEqual(status, 1)
            self.assertEqual(meta["status"], "failed")
            self.assertEqual(len(rows), 1)
            self.assertTrue(output.with_name("partial-response.png").is_file())


class GuidedCalibrationTests(unittest.TestCase):
    def test_calibrate_records_both_bridges_at_all_ten_contact_positions(self):
        fractions = [.05, .15, .25, .35, .45, .55, .65, .75, .85, .95]
        hair_length = .70
        gauge = ForcePort()
        ports = [nullcontext(SimulatedBowPort()), nullcontext(gauge)]
        terminal = StringIO()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "calibration.csv"
            argv = ["--bow-port", "bow", "--force-port", "force", "--output", str(output),
                    "--bow-length-m", str(hair_length), "--samples-per-position", "1", "--settle-s", "0"]
            with (patch("sys.stdin", StringIO("\n" * len(fractions))), redirect_stdout(terminal),
                  redirect_stderr(terminal), patch("bowcal.calibration.open_serial", side_effect=ports)):
                self.assertEqual(calibrate_main(argv), 0, terminal.getvalue())
            with output.open(newline="") as handle:
                reader = csv.DictReader(handle)
                rows = list(reader)
                self.assertEqual(reader.fieldnames[:len(FIELDS)], list(FIELDS))
            meta = json.loads(output.with_suffix(".json").read_text())

        self.assertEqual(meta["status"], "complete")
        self.assertEqual(meta["positions_completed"], fractions)
        self.assertEqual(meta["pairs_recorded"], len(fractions))
        self.assertEqual(len(gauge.writes), len(fractions) + 1)  # Includes preflight.
        self.assertEqual(terminal.getvalue().count("then press Enter to record"), len(fractions))
        self.assertEqual(len(rows), len(fractions))
        self.assertEqual(len({row["bow_seq"] for row in rows}), len(fractions))
        for index, (row, fraction) in enumerate(zip(rows, fractions), start=1):
            distance_m = fraction * hair_length
            self.assertIn(f"Place the contact point {distance_m * 100:.2f} cm from the frog", terminal.getvalue())
            self.assertEqual(int(row["position_index"]), index)
            self.assertEqual(int(row["sample_index"]), 1)
            self.assertAlmostEqual(float(row["position_cm"]), distance_m * 100)
            self.assertAlmostEqual(float(row["distance_m"]), distance_m)
            self.assertAlmostEqual(float(row["distance_fraction"]), fraction)
            self.assertEqual(float(row["force_N"]), 1.25)
            for prefix, raw in (("halfbridge", 500000), ("fullbridge", -170000)):
                self.assertEqual(int(row[f"{prefix}_raw24"]), raw)
                self.assertAlmostEqual(float(row[f"{prefix}_mv"]), raw * 3.3 * 1000 / (8388608 * 32))
            self.assertEqual(int(row["bow_seq"]) - int(row["halfbridge_seq"]), 1)
            self.assertEqual(int(row["bridge_read_gap_us"]), 500)
