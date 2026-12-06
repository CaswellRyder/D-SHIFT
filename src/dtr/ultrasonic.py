"""Elegoo HC-SR04 ultrasonic rangefinder support for Raspberry Pi Zero 2 W.

Uses hardware-timed pigpio DMA edge callbacks when running on a Pi so OpenCV
and Wi-Fi CPU load do not introduce Linux scheduling jitter into microsecond
echo measurements. Pure filtering and capture-gating logic stays hardware-free
for deterministic host testing.

Electrical safety (Elegoo HC-SR04 -> Raspberry Pi Zero 2 W):
- VCC  -> 5V (header pin 2 or 4)
- GND  -> GND (header pin 6)
- TRIG -> 3.3V GPIO output (e.g. BCM 23 / header pin 16)
- ECHO -> 5V output! MUST pass through a resistor voltage divider
          (1 kOhm from ECHO to GPIO, 2 kOhm from GPIO to GND -> 3.33V)
          or a 5V->3.3V level shifter before connecting to Pi GPIO
          (e.g. BCM 24 / header pin 18).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import statistics
import threading
import time

SPEED_OF_SOUND_CM_PER_US = 0.0343  # ~343 m/s at 20 C indoor air
MIN_VALID_CM = 2.0
MAX_VALID_CM = 400.0
MIN_PULSE_US = int(MIN_VALID_CM * 2.0 / SPEED_OF_SOUND_CM_PER_US)  # ~116 us
MAX_PULSE_US = 25000  # ~428 cm; beyond HC-SR04 reliable echo window


def pulse_us_to_cm(pulse_us: float) -> float | None:
    """Convert an HC-SR04 echo pulse width (us) to centimeters, or None if invalid."""
    if not math.isfinite(pulse_us) or pulse_us < MIN_PULSE_US or pulse_us > MAX_PULSE_US:
        return None
    cm = 0.5 * pulse_us * SPEED_OF_SOUND_CM_PER_US
    if cm < MIN_VALID_CM or cm > MAX_VALID_CM:
        return None
    return cm


@dataclass(frozen=True)
class RangeReading:
    range_cm: float | None
    raw_cm: float | None
    age_ms: float | None
    fresh: bool
    samples: int
    timeouts: int
    healthy: bool
    source: str = "hcsr04"

    def to_dict(self) -> dict:
        return dict(
            source=self.source,
            range_cm=round(self.range_cm, 2) if self.range_cm is not None else None,
            raw_cm=round(self.raw_cm, 2) if self.raw_cm is not None else None,
            age_ms=round(self.age_ms, 1) if self.age_ms is not None else None,
            fresh=self.fresh,
            samples=self.samples,
            timeouts=self.timeouts,
            healthy=self.healthy,
        )


class UltrasonicFilter:
    """Median-filtered range estimator with dropout and staleness handling."""

    def __init__(self, window: int = 5, max_age_s: float = 0.5,
                 min_cm: float = MIN_VALID_CM, max_cm: float = MAX_VALID_CM):
        if window < 1 or window % 2 == 0:
            raise ValueError("Median window must be a positive odd integer")
        if max_age_s <= 0 or min_cm <= 0 or max_cm <= min_cm:
            raise ValueError("Invalid ultrasonic filter limits")
        self.window = int(window)
        self.max_age_s = float(max_age_s)
        self.min_cm = float(min_cm)
        self.max_cm = float(max_cm)
        self._buf: deque[tuple[float, float]] = deque(maxlen=self.window)
        self._last_raw_cm: float | None = None
        self._last_valid_at: float | None = None
        self._samples = 0
        self._timeouts = 0

    def reset(self) -> None:
        self._buf.clear()
        self._last_raw_cm = None
        self._last_valid_at = None

    def observe_pulse_us(self, pulse_us: float | None, now: float) -> float | None:
        """Record one raw echo duration in microseconds (or None on timeout)."""
        if pulse_us is None:
            self._timeouts += 1
            return None
        cm = pulse_us_to_cm(pulse_us)
        if cm is None or cm < self.min_cm or cm > self.max_cm:
            self._timeouts += 1
            return None
        self._samples += 1
        self._last_raw_cm = cm
        self._last_valid_at = float(now)
        self._buf.append((float(now), cm))
        return self.median_cm(now)

    def median_cm(self, now: float) -> float | None:
        cutoff = float(now) - self.max_age_s
        recent = [cm for stamp, cm in self._buf if stamp >= cutoff and stamp <= now + 1e-6]
        if not recent:
            return None
        return float(statistics.median(recent))

    def snapshot(self, now: float, healthy: bool = True, source: str = "hcsr04") -> RangeReading:
        med = self.median_cm(now)
        age_ms = None if self._last_valid_at is None else max(0.0, (now - self._last_valid_at) * 1000.0)
        fresh = healthy and med is not None and age_ms is not None and age_ms <= self.max_age_s * 1000.0
        return RangeReading(
            range_cm=med if fresh else None,
            raw_cm=self._last_raw_cm if fresh else None,
            age_ms=age_ms,
            fresh=fresh,
            samples=self._samples,
            timeouts=self._timeouts,
            healthy=healthy,
            source=source,
        )


class CaptureProximityGate:
    """Fuses camera capture phase + recent balloon sighting with ultrasonic range.

    Prevents stray walls, stale medians, or single-echo dropouts from falsely
    triggering captured(): requires the mission to be in `capture` phase, a
    balloon seen recently, and `required_hits` distinct consecutive fresh range
    echoes <= threshold (each advancing `reading.samples` with no intervening
    timeout).
    """

    def __init__(self, threshold_cm: float = 25.0, min_cm: float = 3.0,
                 required_hits: int = 3, max_balloon_absence_s: float = 1.5):
        if threshold_cm <= min_cm or min_cm < 0 or required_hits < 1 or max_balloon_absence_s <= 0:
            raise ValueError("Invalid capture proximity gate configuration")
        self.threshold_cm = float(threshold_cm)
        self.min_cm = float(min_cm)
        self.required_hits = int(required_hits)
        self.max_balloon_absence_s = float(max_balloon_absence_s)
        self._hits = 0
        self._last_balloon_seen: float | None = None
        self._last_samples: int | None = None
        self._last_timeouts: int | None = None
        self._min_samples_after_reset: int = 0

    def reset(self, last_samples: int | None = None) -> None:
        self._hits = 0
        self._last_balloon_seen = None
        if last_samples is not None:
            val = max(0, int(last_samples))
            self._min_samples_after_reset = val
            self._last_samples = val

    def update(self, phase: str, balloon_visible: bool, reading: RangeReading | None, now: float) -> bool:
        if balloon_visible:
            self._last_balloon_seen = float(now)
        if phase != "capture":
            self._hits = 0
            if reading is not None:
                self._last_samples = reading.samples
                self._last_timeouts = reading.timeouts
            return False
        if (reading is None or not reading.fresh or reading.range_cm is None
                or self._last_balloon_seen is None
                or now - self._last_balloon_seen > self.max_balloon_absence_s):
            self._hits = 0
            if reading is not None:
                self._last_samples = reading.samples
                self._last_timeouts = reading.timeouts
            return False
        if reading.samples <= self._min_samples_after_reset:
            self._hits = 0
            self._last_samples = reading.samples
            self._last_timeouts = reading.timeouts
            return False
        if self._last_samples is not None and reading.samples <= self._last_samples:
            if self._last_timeouts is not None and reading.timeouts > self._last_timeouts:
                self._hits = 0
                self._last_timeouts = reading.timeouts
            return False
        prev_timeouts = self._last_timeouts
        self._last_samples = reading.samples
        self._last_timeouts = reading.timeouts
        if prev_timeouts is not None and reading.timeouts > prev_timeouts:
            self._hits = 0
        raw_ok = reading.raw_cm is None or (self.min_cm <= reading.raw_cm <= self.threshold_cm)
        if self.min_cm <= reading.range_cm <= self.threshold_cm and raw_ok:
            self._hits += 1
        else:
            self._hits = 0
        return self._hits >= self.required_hits


class PigpioHCSR04:
    """Background DMA-timed Elegoo HC-SR04 reader via pigpio on Raspberry Pi.

    Fails closed (healthy=False, fresh=False) if pigpiod is unavailable so the
    camera and flight pipeline keep running cleanly without ultrasonic input.
    """

    def __init__(self, trig_gpio: int, echo_gpio: int, rate_hz: float = 12.0,
                 window: int = 5, max_age_s: float = 0.5, host: str = "127.0.0.1", port: int = 8888):
        self.trig_gpio = int(trig_gpio)
        self.echo_gpio = int(echo_gpio)
        self.period_s = 1.0 / max(1.0, min(20.0, float(rate_hz)))
        self.host, self.port = host, int(port)
        self.filter = UltrasonicFilter(window=window, max_age_s=max_age_s)
        self._lock = threading.Lock()
        self._pi = None
        self._cb = None
        self._rise_tick: int | None = None
        self._echo_event = threading.Event()
        self._echo_pulse_us: int | None = None
        self._running = False
        self._healthy = False
        self._error: str | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> bool:
        try:
            import pigpio  # type: ignore[import-not-found]
        except ImportError:
            self._error = "pigpio_not_installed"
            self._healthy = False
            return False
        pi = pigpio.pi(self.host, self.port)
        if not pi.connected:
            self._error = "pigpiod_unreachable"
            self._healthy = False
            return False
        self._pigpio = pigpio
        self._pi = pi
        pi.set_mode(self.trig_gpio, pigpio.OUTPUT)
        pi.write(self.trig_gpio, 0)
        pi.set_mode(self.echo_gpio, pigpio.INPUT)
        self._cb = pi.callback(self.echo_gpio, pigpio.EITHER_EDGE, self._on_edge)
        self._running = True
        self._healthy = True
        self._error = None
        self._thread = threading.Thread(target=self._loop, name="dtr-hcsr04", daemon=True)
        self._thread.start()
        return True

    def _on_edge(self, _gpio: int, level: int, tick: int) -> None:
        if level == 1:
            self._rise_tick = tick
        elif level == 0 and self._rise_tick is not None:
            pulse_us = self._pigpio.tickDiff(self._rise_tick, tick)
            self._rise_tick = None
            self._echo_pulse_us = int(pulse_us)
            self._echo_event.set()

    def _loop(self) -> None:
        while self._running:
            started = time.monotonic()
            self._rise_tick = None
            self._echo_pulse_us = None
            self._echo_event.clear()
            try:
                self._pi.gpio_trigger(self.trig_gpio, 10, 1)
                got = self._echo_event.wait(timeout=0.03)
                pulse = self._echo_pulse_us if got else None
                with self._lock:
                    self.filter.observe_pulse_us(pulse, time.monotonic())
            except Exception as exc:
                with self._lock:
                    self._healthy = False
                    self._error = f"{type(exc).__name__}: {exc}"
                break
            sleep_s = self.period_s - (time.monotonic() - started)
            if sleep_s > 0:
                time.sleep(sleep_s)

    def snapshot(self, now: float | None = None) -> RangeReading:
        now = time.monotonic() if now is None else now
        with self._lock:
            return self.filter.snapshot(now, healthy=self._healthy, source="hcsr04_pigpio")

    @property
    def error(self) -> str | None:
        with self._lock:
            return self._error

    def close(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=0.5)
            self._thread = None
        if self._cb is not None:
            try:
                self._cb.cancel()
            except Exception:
                pass
            self._cb = None
        if self._pi is not None:
            try:
                self._pi.stop()
            except Exception:
                pass
            self._pi = None
        self._healthy = False
