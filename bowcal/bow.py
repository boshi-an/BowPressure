"""Read the shared Bow-v2/v3 version-2 binary UART protocol."""

from __future__ import annotations

import binascii
from collections import deque
from dataclasses import dataclass
import struct
import threading
import time


@dataclass(frozen=True)
class BowSample:
    seq: int
    mcu_read_us: int
    raw24: int
    status: int
    gain: int
    conversion_start_us: int
    ready_after_us: int
    packet_hex: str
    received_monotonic_s: float = 0.0
    received_unix_s: float = 0.0
    epoch: int = 0

    def millivolts(self, avdd_v: float) -> float:
        return self.raw24 * avdd_v * 1000 / (8388608 * self.gain)


@dataclass(frozen=True)
class BowPair:
    """Adjacent half- and full-bridge conversions in that order."""

    half: BowSample
    full: BowSample

    @property
    def epoch(self) -> int:
        return self.half.epoch

    @property
    def received_monotonic_s(self) -> float:
        """Midpoint of the host receipts, which may share a serial chunk."""
        return (self.half.received_monotonic_s + self.full.received_monotonic_s) / 2


class BowDecoder:
    """Resynchronize on valid frames and retain healthy full bridges or pairs.

    ADC H/F packets share their sequence counter. Check sequence continuity
    before filtering H so the normal H/F alternation is not counted as loss.
    """

    def __init__(self, *, paired: bool = False):
        self._paired = paired
        self.buffer = bytearray()
        self.crc_errors = 0
        self.discarded_bytes = 0
        self.invalid_adc = 0
        self.faulted_fullbridge = 0
        self.saturated_fullbridge = 0
        self.faulted_halfbridge = 0
        self.saturated_halfbridge = 0
        self.adc_sequence_gaps = 0
        self.epoch = 0
        self._last_adc_seq = None
        self._last_adc_us = None
        self._pending_half = None

    def diagnostics(self) -> dict:
        counters = (
            "crc_errors", "discarded_bytes", "invalid_adc",
            "faulted_fullbridge", "saturated_fullbridge",
            "adc_sequence_gaps", "epoch",
        )
        if self._paired:
            counters += ("faulted_halfbridge", "saturated_halfbridge")
        return {key: getattr(self, key) for key in counters}

    def feed(self, data: bytes, *, received_monotonic_s: float = 0.0,
             received_unix_s: float = 0.0) -> list[BowSample | BowPair]:
        self.buffer.extend(data)
        samples = []
        while len(self.buffer) >= 2:
            start = self.buffer.find(b"\xa5\x5a")
            if start < 0:
                count = len(self.buffer) - int(self.buffer[-1] == 0xA5)
                self.discarded_bytes += count
                self._pending_half = None
                del self.buffer[:count]
                break
            if start:
                self.discarded_bytes += start
                self._pending_half = None
                del self.buffer[:start]
            if len(self.buffer) < 32:
                break
            frame = bytes(self.buffer[:32])
            if (frame[2] != 2 or frame[3] not in (1, 2, 3, 4, 5, 6, 7)
                    or binascii.crc_hqx(frame[:30], 0xFFFF)
                    != int.from_bytes(frame[30:], "little")):
                self.crc_errors += 1
                self.discarded_bytes += 1
                self._pending_half = None
                del self.buffer[0]
                continue
            del self.buffer[:32]
            if frame[3] != 2:
                continue
            seq, read_us = struct.unpack_from("<II", frame, 4)
            raw, status, channel, gain, start_us, age_us = struct.unpack_from(
                "<iHBBII", frame, 12
            )
            if self._last_adc_us is not None:
                delta = (read_us - self._last_adc_us) & 0xFFFFFFFF
                if delta > 0x80000000:
                    self.epoch += 1
                    self._last_adc_seq = None
                    self._pending_half = None
            if (self._last_adc_seq is not None
                    and (seq - self._last_adc_seq) & 0xFFFFFFFF != 1):
                self.adc_sequence_gaps += 1
                self._pending_half = None
            self._last_adc_seq, self._last_adc_us = seq, read_us
            if channel not in (0, 1) or gain != 32 or not -8388608 <= raw < 8388608:
                self.invalid_adc += 1
                self._pending_half = None
                continue
            if channel == 0 and not self._paired:
                continue
            # Firmware's active-low ADC fault flags; bit 0 is data-ready.
            if ((~(status >> 8)) & 0xFE) or not (status & 0x0100):
                if channel == 0:
                    self.faulted_halfbridge += 1
                else:
                    self.faulted_fullbridge += 1
                self._pending_half = None
                continue
            if raw in (-8388608, 8388607):
                if channel == 0:
                    self.saturated_halfbridge += 1
                else:
                    self.saturated_fullbridge += 1
                self._pending_half = None
                continue
            sample = BowSample(
                seq, read_us, raw, status, gain, start_us, age_us,
                frame.hex(), received_monotonic_s=received_monotonic_s,
                received_unix_s=received_unix_s, epoch=self.epoch,
            )
            if not self._paired:
                samples.append(sample)
            elif channel == 0:
                self._pending_half = sample
            else:
                half, self._pending_half = self._pending_half, None
                if half is None:
                    continue
                # The firmware alternates channels in nominal 500 µs ADC slots.
                interval = (sample.mcu_read_us - half.mcu_read_us) & 0xFFFFFFFF
                if (seq - half.seq) & 0xFFFFFFFF == 1 and 250 <= interval <= 750:
                    samples.append(BowPair(half=half, full=sample))
        return samples


class BowStream:
    """Continuously drain the serial port, including during operator prompts.

    Timestamps are host receipt times, not synchronized device sample times.
    A bounded history permits matching around a force request's midpoint.
    """

    def __init__(self, port, history_size: int = 10000, *, paired: bool = False):
        self.port = port
        self._paired = paired
        self.decoder = BowDecoder(paired=paired)
        self.samples = deque(maxlen=history_size)
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._error = None
        self._thread = threading.Thread(target=self._read, name="bow-reader", daemon=True)

    def __enter__(self):
        self.port.reset_input_buffer()
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join(timeout=2)

    def _read(self):
        try:
            while not self._stop.is_set():
                chunk = self.port.read(min(4096, max(1, self.port.in_waiting)))
                monotonic, unix = time.monotonic(), time.time()
                with self._condition:
                    decoded = self.decoder.feed(chunk, received_monotonic_s=monotonic,
                                                received_unix_s=unix)
                    # Never match a pre-reset sample with a post-reset query.
                    if self.samples and self.samples[-1].epoch != self.decoder.epoch:
                        self.samples.clear()
                    self.samples.extend(s for s in decoded if s.epoch == self.decoder.epoch)
                    self._condition.notify_all()
        except Exception as exc:
            with self._condition:
                self._error = exc
                self._condition.notify_all()

    def nearest(self, target: float, *, since: float, max_skew: float,
                timeout: float) -> BowSample | BowPair:
        """Wait for receipt time to cross target, then select the nearest sample."""
        deadline = time.monotonic() + timeout
        with self._condition:
            initial_half_clipped = self.decoder.saturated_halfbridge
            initial_full_clipped = self.decoder.saturated_fullbridge
            while True:
                if self._error:
                    raise RuntimeError(f"Bow serial reader failed: {self._error}") from self._error
                candidates = [s for s in self.samples
                              if (s.half if self._paired else s).received_monotonic_s >= since]
                if candidates and candidates[-1].received_monotonic_s >= target:
                    sample = min(candidates, key=lambda s: abs(s.received_monotonic_s - target))
                    skew = abs(sample.received_monotonic_s - target)
                    if self._paired:
                        skew = max(abs(s.received_monotonic_s - target) for s in (sample.half, sample.full))
                    if skew > max_skew:
                        raise TimeoutError(
                            f"Bow/force host timing skew {skew:.4f}s exceeds {max_skew:.4f}s"
                        )
                    return sample
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    wanted = "half/full-bridge pairs" if self._paired else "full-bridge data"
                    half_clipped = self.decoder.saturated_halfbridge - initial_half_clipped
                    full_clipped = self.decoder.saturated_fullbridge - initial_full_clipped
                    if half_clipped or full_clipped:
                        raise TimeoutError(
                            f"No fresh, healthy {wanted}. ADC clipping during the wait "
                            f"(half bridge = {half_clipped}, full bridge = {full_clipped} samples). "
                            "Unload the bow and check the bridge wiring."
                        )
                    raise TimeoutError(f"No fresh, healthy {wanted}; check bow port/baud/wiring")
                self._condition.wait(min(remaining, 0.05))

    def diagnostics(self) -> dict:
        with self._condition:
            return self.decoder.diagnostics()
