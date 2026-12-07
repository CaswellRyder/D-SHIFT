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
FRAME_LOOKBACK_ATTEMPTS = 64


def pulse_us_to_cm(pulse_us: float) -> float | None:
    """Convert an HC-SR04 echo pulse width (us) to centimeters, or None if invalid."""
    if not math.isfinite(pulse_us) or pulse_us < MIN_PULSE_US or pulse_us > MAX_PULSE_US:
        return None
    cm = 0.5 * pulse_us * SPEED_OF_SOUND_CM_PER_US
    if cm < MIN_VALID_CM or cm > MAX_VALID_CM:
        return None
    return cm


@dataclass(frozen=True)
class RangeEcho:
    sample: int
    time: float
    range_cm: float | None
    raw_cm: float
    timeouts: int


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
    recent_echoes: tuple[RangeEcho, ...] | None = None
    max_age_s: float | None = None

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
        # Camera work can overlap newer sensor attempts. Keep the lookback
        # independent of the median window, which applies at the frame time.
        self._attempts: deque[tuple[float, int, int]] = deque(maxlen=FRAME_LOOKBACK_ATTEMPTS)
        self._echoes: deque[RangeEcho] = deque(maxlen=self.window + FRAME_LOOKBACK_ATTEMPTS)
        self._samples = 0
        self._timeouts = 0

    def reset(self) -> None:
        self._echoes.clear()

    def observe_pulse_us(self, pulse_us: float | None, now: float) -> float | None:
        """Record one raw echo duration in microseconds (or None on timeout)."""
        stamp = float(now)
        cm = pulse_us_to_cm(pulse_us) if pulse_us is not None else None
        if cm is None or cm < self.min_cm or cm > self.max_cm:
            self._timeouts += 1
            self._attempts.append((stamp, self._samples, self._timeouts))
            return None
        self._samples += 1
        self._attempts.append((stamp, self._samples, self._timeouts))
        distances = [echo.raw_cm for echo in self._echo_window(stamp)
                     if stamp - echo.time <= self.max_age_s]
        distances.append(cm)
        median = float(statistics.median(distances[-self.window:]))
        self._echoes.append(RangeEcho(self._samples, stamp, median, cm, self._timeouts))
        return median

    def sample_watermark(self) -> int:
        return self._samples

    def median_cm(self, now: float) -> float | None:
        return self.snapshot(now).range_cm

    def _echo_window(self, now: float) -> list[RangeEcho]:
        return [echo for echo in self._echoes if echo.time <= now][-self.window:]

    def snapshot(self, now: float, healthy: bool = True, source: str = "hcsr04") -> RangeReading:
        attempt = next((item for item in reversed(self._attempts) if item[0] <= now), None)
        samples, timeouts = attempt[1:] if attempt is not None else (0, 0)
        echoes = [echo for echo in self._echoes if echo.time <= now] if attempt is not None else []
        age_ms = (now - echoes[-1].time) * 1000.0 if echoes else None
        recent = tuple(echo for echo in echoes if now - echo.time <= self.max_age_s)
        fresh = healthy and bool(recent)
        return RangeReading(
            range_cm=float(statistics.median(echo.raw_cm for echo in recent[-self.window:])) if fresh else None,
            raw_cm=recent[-1].raw_cm if fresh else None,
            age_ms=age_ms,
            fresh=fresh,
            samples=samples,
            timeouts=timeouts,
            healthy=healthy,
            source=source,
            recent_echoes=recent,
            max_age_s=self.max_age_s,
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
        self._hit_times: deque[float] = deque(maxlen=self.required_hits)
        self._last_balloon_seen: float | None = None
        self._last_samples: int | None = None
        self._last_timeouts: int | None = None
        self._sighting_started_at = float("-inf")
        self._last_unavailable_at = float("-inf")

    def reset(self, last_samples: int | None = None) -> None:
        self._hit_times.clear()
        self._last_balloon_seen = None
        self._last_timeouts = None
        if last_samples is not None:
            self._last_samples = max(self._last_samples or 0, last_samples)

    def start_capture(self, sample_watermark: int) -> None:
        """Exclude live echoes recorded before capture entry completed."""
        self._hit_times.clear()
        self._last_samples = max(self._last_samples or 0, sample_watermark)

    def update(self, phase: str, balloon_visible: bool, reading: RangeReading | None, now: float,
               *, capture_started_at: float | None = None) -> bool:
        if balloon_visible:
            if (self._last_balloon_seen is None
                    or now - self._last_balloon_seen > self.max_balloon_absence_s):
                self._sighting_started_at = now
                self._hit_times.clear()
            self._last_balloon_seen = float(now)
        if reading is None:
            self._hit_times.clear()
            self._last_unavailable_at = now
            return False

        last_samples = self._last_samples or 0
        prev_timeouts = self._last_timeouts
        self._last_samples = max(last_samples, reading.samples)
        self._last_timeouts = reading.timeouts
        if (phase != "capture" or not reading.healthy or not reading.fresh
                or not self._close(reading.range_cm)
                or self._last_balloon_seen is None
                or not 0 <= now - self._last_balloon_seen <= self.max_balloon_absence_s):
            self._hit_times.clear()
            return False

        if prev_timeouts is not None and reading.timeouts != prev_timeouts:
            self._hit_times.clear()
        if reading.samples <= last_samples:
            return False

        if reading.max_age_s is not None:
            while self._hit_times and now - self._hit_times[0] > reading.max_age_s:
                self._hit_times.popleft()

        echoes = reading.recent_echoes
        if echoes is None:
            # A snapshot without history can substantiate only its newest echo.
            if prev_timeouts is not None and reading.timeouts != prev_timeouts:
                return False  # The relative order of the echo and timeout is unknown.
            if reading.age_ms is None or not math.isfinite(reading.age_ms) or reading.age_ms < 0:
                self._hit_times.clear()
                return False
            raw_cm = reading.raw_cm
            echoes = (RangeEcho(reading.samples, now - reading.age_ms / 1000.0,
                                reading.range_cm, raw_cm, reading.timeouts),)
        if (not echoes or echoes[-1].sample != reading.samples
                or echoes[-1].timeouts != reading.timeouts):
            # The last attempt failed even if the previous median is still fresh.
            self._hit_times.clear()
            return False
        min_echo_time = self._last_unavailable_at
        if capture_started_at is not None:
            min_echo_time = max(min_echo_time, capture_started_at)
        for echo in echoes:
            if echo.sample <= last_samples:
                continue
            if echo.sample != last_samples + 1:
                self._hit_times.clear()
            last_samples = echo.sample
            if (echo.timeouts != reading.timeouts
                    or echo.time < self._sighting_started_at
                    or not min_echo_time < echo.time <= now
                    or not self._close(echo.range_cm)
                    or not self._close(echo.raw_cm)):
                self._hit_times.clear()
            else:
                self._hit_times.append(echo.time)
        return len(self._hit_times) == self.required_hits

    def _close(self, cm: float | None) -> bool:
        return cm is not None and self.min_cm <= cm <= self.threshold_cm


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
        self._edge_lock = threading.Lock()
        self._pi = None
        self._cb = None
        self._ping_seq = 0
        self._rise_tick: int | None = None
        self._rise_seq = -1
        self._echo_event = threading.Event()
        self._stop_event = threading.Event()
        self._echo_pulse_us: int | None = None
        self._echo_seq = -1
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
        self._stop_event.clear()
        self._running = True
        self._healthy = True
        self._error = None
        self._thread = threading.Thread(target=self._loop, name="dtr-hcsr04", daemon=True)
        self._thread.start()
        return True

    def _on_edge(self, _gpio: int, level: int, tick: int) -> None:
        with self._edge_lock:
            seq = self._ping_seq
            if level == 1:
                self._rise_tick = tick
                self._rise_seq = seq
            elif level == 0 and self._rise_tick is not None and self._rise_seq == seq:
                pulse_us = self._pigpio.tickDiff(self._rise_tick, tick)
                self._rise_tick = None
                self._rise_seq = -1
                self._echo_pulse_us = int(pulse_us)
                self._echo_seq = seq
                self._echo_event.set()

    def _loop(self) -> None:
        while self._running:
            started = time.monotonic()
            with self._edge_lock:
                self._ping_seq += 1
                seq = self._ping_seq
                self._rise_tick = None
                self._rise_seq = -1
                self._echo_pulse_us = None
                self._echo_seq = -1
                self._echo_event.clear()
            try:
                self._pi.gpio_trigger(self.trig_gpio, 10, 1)
                got = self._echo_event.wait(timeout=0.03)
                if not self._running:
                    break
                with self._edge_lock:
                    pulse = self._echo_pulse_us if (got and self._echo_seq == seq) else None
                with self._lock:
                    self._healthy = True
                    self._error = None
                    self.filter.observe_pulse_us(pulse, time.monotonic())
            except Exception as exc:
                with self._lock:
                    self._healthy = False
                    self._error = f"{type(exc).__name__}: {exc}"
                if self._stop_event.wait(0.25):
                    break
                continue
            sleep_s = self.period_s - (time.monotonic() - started)
            if sleep_s > 0 and self._stop_event.wait(sleep_s):
                break

    def snapshot(self, now: float | None = None) -> RangeReading:
        now = time.monotonic() if now is None else now
        with self._lock:
            return self.filter.snapshot(now, healthy=self._healthy, source="hcsr04_pigpio")

    def sample_watermark(self) -> int:
        """Read the cumulative valid count at the live mission transition."""
        with self._lock:
            return self.filter.sample_watermark()

    @property
    def error(self) -> str | None:
        with self._lock:
            return self._error

    def close(self) -> None:
        self._running = False
        self._stop_event.set()
        self._echo_event.set()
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
