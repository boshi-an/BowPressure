from collections import deque
import csv
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import MagicMock, Mock

from bowcal.bow import BowSample
from bowcal.calibration import POSITIONS, Recording, open_force_gauge, parse_args, run_sequence
from bowcal.force import ForceGauge, ForceSample, RSProGauge


POSITIVE_NEWTONS = b'\x0241590200000028\r'
NEGATIVE_NEWTONS = b'\x0241591200000028\r'


def frame(digits, *, unit=59, sign=0, decimals=2):
    return f'\x0241{unit:02}{sign}{decimals}{digits:08}\r'.encode('ascii')


class StreamingPort:
    """Feed live data after each purge, with deliberate fragmentation."""

    baudrate = 9600
    timeout = .05

    def __init__(self, batches, *, buffered=b'', fragment_size=3):
        self.batches = deque(batches)
        self.pending = bytearray(buffered)
        self.fragment_size = fragment_size
        self.purges = 0

    @property
    def in_waiting(self):
        return len(self.pending)

    def reset_input_buffer(self):
        self.purges += 1
        self.pending.clear()
        if self.batches:
            self.pending.extend(self.batches.popleft())

    def read(self, size):
        if not self.pending:
            time.sleep(min(self.timeout, .001))
        read = bytes(self.pending[:min(size, self.fragment_size)])
        del self.pending[:len(read)]
        return read

    def write(self, data):
        raise AssertionError('The continuous gauge must receive no serial writes')


class ReceiptTimeBow:
    """Return one distinct bridge sample 3 ms after each pairing target."""

    def __init__(self):
        self.requests = []

    def nearest(self, target, *, since, max_skew, timeout):
        self.requests.append((target, since))
        return BowSample(seq=len(self.requests), mcu_read_us=1500, raw24=-123456,
                         status=0xFF60, gain=32, conversion_start_us=1100,
                         ready_after_us=400, packet_hex='', received_monotonic_s=target + .003)

    def diagnostics(self):
        return {}


class RSProTests(unittest.TestCase):
    def test_live_positive_and_negative_frames_with_receive_timestamps(self):
        persisted_frame = frame(9999)
        # Take only a complete live frame after purge. A valid old suffix and
        # extra frame from one read must not be accepted on a later read.
        port = StreamingPort([persisted_frame[1:] + POSITIVE_NEWTONS + persisted_frame,
                              NEGATIVE_NEWTONS], buffered=persisted_frame)
        gauge = RSProGauge(port, timeout=.2)
        started = time.monotonic()
        for expected, raw in ((.28, POSITIVE_NEWTONS), (-.28, NEGATIVE_NEWTONS)):
            with self.subTest(expected=expected):
                sample = gauge.read()
                self.assertIsInstance(sample, ForceSample)
                self.assertAlmostEqual(sample.newtons, expected)
                self.assertEqual((sample.unit_code, sample.unit), (59, 'N'))
                self.assertEqual(sample.request_hex, '')
                self.assertIsNone(sample.request_monotonic_s)
                self.assertIsNone(sample.roundtrip_ms)
                self.assertEqual(sample.response_hex, raw.hex())
                self.assertEqual(sample.midpoint, sample.response_monotonic_s)
                self.assertLessEqual(started, sample.response_monotonic_s)
                self.assertLessEqual(sample.response_monotonic_s, time.monotonic())
                self.assertEqual(port.timeout, .05)
                started = sample.response_monotonic_s
        self.assertEqual(port.purges, 2)

    def test_uses_newest_valid_frame_when_serial_delivers_a_batch(self):
        port = StreamingPort([POSITIVE_NEWTONS + NEGATIVE_NEWTONS + frame(4, sign=2)],
                             fragment_size=256)
        sample = RSProGauge(port, timeout=.2).read()
        self.assertEqual(sample.response_hex, NEGATIVE_NEWTONS.hex())

    def test_supported_units_and_decimal_positions(self):
        units = [(55, 'kgf', 9.80665), (56, 'lbf', 4.4482216152605),
                 (57, 'gf', .00980665), (58, 'ozf', .27801385095378125)]
        for decimals, (unit_code, unit, newtons_per_unit) in enumerate(units):
            with self.subTest(unit=unit):
                reading = frame(125, unit=unit_code, sign=1, decimals=decimals)
                sample = RSProGauge(StreamingPort([reading]), timeout=.2).read()
                self.assertEqual(sample.unit_code, unit_code)
                self.assertEqual(sample.unit, unit)
                expected = -125 / 10**decimals
                self.assertAlmostEqual(sample.value, expected)
                self.assertAlmostEqual(sample.newtons, expected * newtons_per_unit)

    def test_rejects_incomplete_and_malformed_frames_with_bounded_timeout(self):
        for payload in (b'', POSITIVE_NEWTONS[1:], POSITIVE_NEWTONS[:-1],
                        POSITIVE_NEWTONS[:-1] + b'\n', frame(28, unit=60),
                        frame(28, sign=2), frame(28, decimals=4),
                        b'\x0241590200000X28\r'):
            with self.subTest(payload=payload):
                port = StreamingPort([payload], buffered=POSITIVE_NEWTONS)
                started = time.monotonic()
                with self.assertRaisesRegex(TimeoutError, 'No valid RS PRO'):
                    RSProGauge(port, timeout=.015).read()
                self.assertLess(time.monotonic() - started, .2)
                self.assertEqual(port.timeout, .05)


class RSProCalibrationTests(unittest.TestCase):
    def args(self, output, *extra):
        return parse_args(['--bow-port', 'bow', '--force-port', 'force',
                           '--output', str(output), '--samples-per-position', '2',
                           '--poll-hz', '1000', '--settle-s', '0', *extra])

    def test_cli_keeps_hp50_as_default(self):
        self.assertEqual(self.args(Path('pairs.csv')).force_gauge, 'hp50')

    def test_cable_control_line_is_set_before_opening_each_profile(self):
        profiles = [('rspro-1113689', None, RSProGauge, True),
                    ('hp50', 1, ForceGauge, False)]
        for profile, address, gauge_type, dtr in profiles:
            with self.subTest(profile=profile):
                port = MagicMock(baudrate=9600)
                port.__enter__.return_value = port
                serial_module = Mock()
                serial_module.Serial.return_value = port
                opened = []
                port.open.side_effect = lambda: opened.append((port.port, port.dtr, port.rts))
                with open_force_gauge(serial_module, 'force', profile, 9600, address, .2) as gauge:
                    self.assertIsInstance(gauge, gauge_type)
                    self.assertEqual(opened, [('force', dtr, False)])
                port.__exit__.assert_called_once_with(None, None, None)

    def test_calibrates_all_positions_with_fresh_frames_and_receipt_pairing(self):
        port = StreamingPort([POSITIVE_NEWTONS] * (2 * len(POSITIONS)))
        bow = ReceiptTimeBow()

        def prompt(_):
            port.pending.extend(NEGATIVE_NEWTONS)
            return ''

        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'pairs.csv'
            args = self.args(output, '--force-gauge', 'rspro-1113689')
            with Recording(output, vars(args) | {'output': str(output)}) as recording:
                run_sequence(bow, RSProGauge(port, timeout=.2), recording, args,
                             prompt=prompt, report=lambda _: None)
            with output.open(newline='') as f:
                rows = list(csv.DictReader(f))
            metadata = json.loads(output.with_suffix('.json').read_text())

        self.assertEqual(len(rows), 2 * len(POSITIONS))
        self.assertEqual(port.purges, len(rows))
        self.assertEqual(metadata['status'], 'complete')
        self.assertEqual(metadata['positions_completed'], list(POSITIONS))
        self.assertEqual(metadata['settings']['force_gauge'], 'rspro-1113689')
        self.assertIn('receipt', metadata['pairing'].lower())
        self.assertNotIn('midpoint', metadata['pairing'].lower())
        for row, (target, since) in zip(rows, bow.requests):
            self.assertAlmostEqual(float(row['force_N']), .28)
            self.assertEqual(float(row['force_response_monotonic_s']), target)
            self.assertGreaterEqual(target, since)
            self.assertAlmostEqual(float(row['pair_skew_ms']), 3., places=5)
            for field in ('force_roundtrip_ms', 'force_request_hex', 'force_request_monotonic_s'):
                self.assertEqual(row[field], '')
            self.assertEqual(row['force_response_hex'], POSITIVE_NEWTONS.hex())

    def test_stream_timeout_preserves_the_first_row_of_an_incomplete_position(self):
        port = StreamingPort([POSITIVE_NEWTONS, NEGATIVE_NEWTONS[:-1]])
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'pairs.csv'
            args = self.args(output, '--force-gauge', 'rspro-1113689')
            with self.assertRaises(TimeoutError):
                with Recording(output, {'force_gauge': args.force_gauge}) as recording:
                    run_sequence(ReceiptTimeBow(), RSProGauge(port, timeout=.025), recording, args,
                                 prompt=lambda _: '', report=lambda _: None)
            with output.open(newline='') as f:
                rows = list(csv.DictReader(f))
            metadata = json.loads(output.with_suffix('.json').read_text())

        self.assertEqual(len(rows), 1)
        self.assertEqual(metadata['status'], 'failed')
        self.assertEqual(metadata['pairs_recorded'], 1)
        self.assertEqual(metadata['positions_completed'], [])
