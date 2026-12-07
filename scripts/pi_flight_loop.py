"""Bounded flight-vision loop: per-frame tracker + low-priority full search + mission messages.

Writes the Pi -> ESP32 messages to JSONL logs. With --i2c-bus, also sends each
message as a 20-byte packet (dtr.flight.encode_i2c) to the ESP32 I2C slave.
Use --replay to run on stored frames off the Pi.
"""

import argparse
from collections import Counter
import glob
import json
from pathlib import Path
import time

import cv2
import numpy as np
from PIL import Image

from dtr.flight import ColorTracker, Mission, encode, encode_v2, encode_i2c
from dtr.esp32_link import I2CLink, NullLink
from dtr.flight_pipeline import FlightPipeline
from dtr.flight_telemetry import add_mapping_arguments, mapping_from_args
from dtr.goal_square import GOAL_COLORS
from dtr.search_worker import DEFAULT_BALLOON_LIMIT, ModelSearch, SearchWorker

SENSOR = (1296, 972)  # 2x2 binned, full field of view.


class Camera:
    def __init__(self, fps, exposure_ev=None, awb_mode=None):
        from libcamera import Transform, controls as libcamera_controls
        from picamera2 import Picamera2

        cam_controls = {"FrameRate": fps}
        if exposure_ev is not None:
            cam_controls["ExposureValue"] = float(exposure_ev)
        if awb_mode is not None:
            mode_map = {
                "auto": libcamera_controls.AwbModeEnum.Auto,
                "indoor": libcamera_controls.AwbModeEnum.Indoor,
                "fluorescent": libcamera_controls.AwbModeEnum.Fluorescent,
                "tungsten": libcamera_controls.AwbModeEnum.Tungsten,
                "daylight": libcamera_controls.AwbModeEnum.Daylight,
            }
            if awb_mode not in mode_map:
                raise ValueError(f"Unsupported awb_mode {awb_mode!r}")
            cam_controls["AwbMode"] = mode_map[awb_mode]

        self.camera = Picamera2()
        try:
            self.camera.configure(self.camera.create_video_configuration(
                main={"size": (320, 240), "format": "RGB888"},
                sensor={"output_size": SENSOR, "bit_depth": 10},
                controls=cam_controls,
                buffer_count=3,
                queue=False,
                transform=Transform(hflip=True, vflip=True),
            ))
            self.camera.start()
        except BaseException:
            self.camera.close()
            raise
        time.sleep(1)

    def read(self):
        request = self.camera.capture_request()
        try:
            self.last_metadata = request.get_metadata()
            rgb = request.make_array("main")
            if rgb.flags.writeable:
                cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB, dst=rgb)  # RGB888 is BGR in memory; convert in place.
            else:
                rgb = cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB)
        finally:
            request.release()
        return rgb, time.monotonic()

    def close(self):
        self.camera.close()


class Replay:
    def __init__(self, pattern, fps):
        paths = sorted(glob.glob(pattern))
        if not paths:
            raise ValueError("No replay frames")
        self.frames = [np.asarray(Image.open(p).convert("RGB").resize((320, 240))) for p in paths]
        self.period, self.index, self.next = 1 / fps, 0, time.monotonic()

    def read(self):
        self.next += self.period
        time.sleep(max(0.0, self.next - time.monotonic()))
        rgb = self.frames[self.index % len(self.frames)]
        self.index += 1
        return rgb, time.monotonic()

    def close(self):
        pass


def summary(values):
    values = np.asarray(values, float)
    if not len(values):
        return None
    return dict(mean=round(float(values.mean()), 1), p50=round(float(np.percentile(values, 50)), 1),
                p90=round(float(np.percentile(values, 90)), 1), max=round(float(values.max()), 1))


def run(source, worker, tracker, mission, seconds, telemetry=None, link=None):
    link = link or NullLink()
    lines, loop_times, refresh_times, search_ms, lag_ms = [], [], [], [], []
    commands = Counter()
    pipeline = FlightPipeline(worker, tracker, mission, telemetry=telemetry)
    draft_lines = []
    v2_lines = []

    def send_message(msg):
        return link.send(encode_i2c(msg))

    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rgb, now = source.read()
        frame = pipeline.step(rgb, now, on_message=send_message)
        result = frame["search_result"]
        if result is not None:
            refresh_times.append(now)
            search_ms.append(result["search_ms"])
            lag_ms.append((now - result["frame_time"]) * 1000)
        message = frame["message"]
        commands[message["cmd"]] += 1
        outgoing = frame.get('flight_telemetry', {}).get('outgoing')
        if outgoing is not None:
            lines.append(outgoing['legacy_jsonl'])
            v2_lines.append(outgoing['wire_v2_jsonl'])
            draft_lines.append(outgoing['draft_jsonl'])
        else:
            lines.append(encode(message))
            v2_lines.append(encode_v2(message))
        loop_times.append(time.monotonic())
    return lines, dict(link_sent=link.sent, link_errors=link.errors, link_last_error=link.last_error,
        frames=len(loop_times),
        loop_fps=round((len(loop_times) - 1) / (loop_times[-1] - loop_times[0]), 2),
        loop_gap_ms=summary(np.diff(loop_times) * 1000),
        search_results=len(refresh_times),
        search_refresh_ms=summary(np.diff(refresh_times) * 1000),
        search_ms=summary(search_ms),
        result_lag_ms=summary(lag_ms),
        worker_restarts=worker.restarts, worker_errors=worker.errors,
        commands=dict(commands),
        esp32_draft_lines=draft_lines,
        wire_v2_lines=v2_lines,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--balloon-model", required=True)
    parser.add_argument("--goal-model", required=True)
    parser.add_argument("--balloon-limit", type=int, default=DEFAULT_BALLOON_LIMIT)
    parser.add_argument("--goal-color", required=True, choices=GOAL_COLORS)
    parser.add_argument("--phase", choices=("balloon", "goal"), default="balloon",
                        help="start phase; goal acts as if a balloon is already held")
    parser.add_argument("--log", required=True, help="JSONL message log to create")
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--fps", type=float, default=20)
    parser.add_argument("--replay", help="glob of stored frames instead of the camera")
    parser.add_argument("--i2c-bus", type=int)
    parser.add_argument("--i2c-address", type=lambda s: int(s, 0), default=0x42)
    parser.add_argument("--niceness", type=int, default=19)
    add_mapping_arguments(parser)
    args = parser.parse_args()
    if not 1 <= args.balloon_limit <= 64:
        parser.error("Balloon limit must be between 1 and 64")
    if not 2 <= args.seconds <= 600 or not 1 <= args.fps <= 40:
        parser.error("Require seconds 2..600 and fps 1..40")
    log = Path(args.log)
    draft_log = log.with_name(log.stem + '.esp32-draft.jsonl')
    if log.exists() or draft_log.exists():
        raise FileExistsError('A requested log already exists')
    cv2.setNumThreads(1)
    telemetry = mapping_from_args(args)

    mission = Mission(args.goal_color, target_sizes=telemetry.geometry.sizes,
                      vector=telemetry.vector_creator())
    if args.phase == "goal":
        mission.captured()
    worker = SearchWorker(ModelSearch(args.balloon_model, args.goal_model, args.balloon_limit,
                                      cv_threads=1),
                          niceness=args.niceness)
    source = None
    try:
        worker.start()
        started = time.monotonic()
        source = Replay(args.replay, args.fps) if args.replay else Camera(args.fps)
        worker.wait_ready()
        ready_s = time.monotonic() - started
        link = I2CLink(args.i2c_bus, args.i2c_address) if args.i2c_bus is not None else NullLink()
        try:
            lines, report = run(source, worker, ColorTracker(), mission, args.seconds,
                                telemetry=telemetry, link=link)
        finally:
            link.close()
    finally:
        if source is not None:
            source.close()
        worker.close()
    with log.with_name(log.stem + '-v2.jsonl').open('w', encoding='utf-8') as stream:
        stream.writelines(report.pop('wire_v2_lines'))
    with log.open('w', encoding='utf-8') as stream:
        stream.writelines(lines)  # Written after the loop: no disk I/O while timing.
    with draft_log.open('w', encoding='utf-8') as stream:
        stream.writelines(report.pop('esp32_draft_lines'))
    report.update(worker_ready_s=round(ready_s, 2), source="replay" if args.replay else "camera",
                  fps=args.fps, goal_color=args.goal_color, start_phase=args.phase, log=str(log),
                  esp32_draft_log=str(draft_log))
    print(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
