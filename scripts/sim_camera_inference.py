"""Run the Pi search, tracker, mission and telemetry on offline RGB frames.

Frame time is supplied by the caller. Host search and pipeline durations are
measured separately. No Pi camera, transport or actuator is opened here.
"""

import argparse
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import platform
import time
from types import SimpleNamespace

import numpy as np
from PIL import Image, ImageOps

from dtr.flight import ColorTracker, Mission
from dtr.flight_pipeline import FlightPipeline
from dtr.flight_telemetry import mapping_from_args
from dtr.runtime import _load_interpreter
from dtr.search_worker import DEFAULT_BALLOON_LIMIT, FRAME_SHAPE, ModelSearch


ROOT = Path(__file__).resolve().parents[1]
PARITY_INPUTS = ROOT / 'output/tflite-arm64-20261201/inputs'
PI_BUNDLE = ROOT / 'artifacts/lab-practice-20261109/Find Target Practice Kit/Pi Bundle'
BALLOON_MODEL = PARITY_INPUTS / 'balloon.tflite'
GOAL_MODEL = PARITY_INPUTS / 'goal.tflite'
LENS_CALIBRATION = PI_BUNDLE / 'configs/lens-calibration.json'
CAMERA_MOUNT = ROOT / 'configs/camera_mount.json'
TARGET_SIZES = ROOT / 'configs/target_sizes.json'
FRAME_SIZE = (FRAME_SHAPE[1], FRAME_SHAPE[0])


def file_identity(path):
    path = Path(path).resolve()
    return {'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


class OfflineSearch:
    """Run the real search on submit and deliver it on the next frame’s poll."""

    def __init__(self, search):
        self.search = search
        self.clear()

    def clear(self):
        self.pending = None
        self.error = None
        self.errors = 0

    def poll(self):
        result, self.pending = self.pending, None
        return result

    def submit(self, rgb, frame_time, phase):
        started = time.perf_counter()
        try:
            detections = self.search(rgb, phase)
        except Exception as error:  # Mirror the worker’s recoverable search errors.
            self.errors += 1
            self.error = repr(error)
            return True
        self.error = None
        self.pending = {
            'frame_time': frame_time,
            'phase': phase,
            'detections': detections,
            'search_ms': (time.perf_counter() - started) * 1000,
        }
        return True


class SimCameraInference:
    """Keep Pi tracker and mission state across 320×240 Pillow RGB frames.

    The default source is replay. Use source='camera' for a manual shadow test
    that exercises the Go bridge's production camera source check.
    """

    def __init__(
        self,
        *,
        balloon_model=BALLOON_MODEL,
        goal_model=GOAL_MODEL,
        lens_calibration=LENS_CALIBRATION,
        camera_mount=CAMERA_MOUNT,
        target_sizes=TARGET_SIZES,
        phase='balloon',
        goal_color='orange',
        source='replay',
    ):
        if source not in ('replay', 'camera'):
            raise ValueError('Choose the replay or camera source label')
        self.source = source
        mapping_args = SimpleNamespace(
            lens_calibration=lens_calibration, camera_mount=camera_mount, target_sizes=target_sizes
        )
        self.mapping = mapping_from_args(mapping_args)
        self.sizes = self.mapping.geometry.sizes
        self.vector = self.mapping.vector_creator()
        paths = {'balloon': Path(balloon_model), 'goal': Path(goal_model)}
        models = {
            phase: {'weights': file_identity(path), 'metadata': file_identity(path.with_suffix('.json'))}
            for phase, path in paths.items()
        }
        _, backend = _load_interpreter()
        search = ModelSearch(balloon_model, goal_model, DEFAULT_BALLOON_LIMIT,
                             num_threads=1, cv_threads=1)()
        self.worker = OfflineSearch(search)
        self.identity = {
            'execution': 'offline_host',
            'schedule': 'search each submitted frame, consume on the next frame',
            'timing': 'host pipeline_ms includes host search_ms; telemetry uses caller frame time',
            'frame_size': list(FRAME_SIZE),
            'runtime_backend': backend,
            'machine': platform.machine(),
            'platform': platform.system(),
            'tflite_threads': 1,
            'opencv_threads': 1,
            'balloon_limit': DEFAULT_BALLOON_LIMIT,
            'balloon_profile': 'GREEN_PURPLE_PROFILE',
            'models': models,
            'lens_calibration': file_identity(lens_calibration) if lens_calibration else None,
            'camera_mount': file_identity(camera_mount),
            'target_sizes': file_identity(target_sizes),
        }
        self.reset(phase=phase, goal_color=goal_color)

    def reset(self, *, phase='balloon', goal_color='orange'):
        """Open an independent simulated camera sequence with the same frozen models."""
        mission = Mission(goal_color, target_sizes=self.sizes, vector=self.vector)
        pipeline = FlightPipeline(self.worker, ColorTracker(), mission, telemetry=self.mapping)
        pipeline.configure(phase, goal_color, 0.0)
        self.worker.clear()
        self.pipeline = pipeline
        self.frame_times = deque(maxlen=100)
        self.search_count = 0

    def step(self, image: Image.Image, *, now: float):
        """Return the current search, production selection and Pi HTTP telemetry."""
        if not isinstance(image, Image.Image) or image.mode != 'RGB' or image.size != FRAME_SIZE:
            raise ValueError(f'Expected a Pillow RGB image sized {FRAME_SIZE}')
        if not math.isfinite(now) or now < 0 or (self.frame_times and now <= self.frame_times[-1]):
            raise ValueError('Frame time must be finite, nonnegative and strictly increasing')
        started = time.perf_counter()
        row = self.pipeline.step(np.asarray(image), now)
        pipeline_ms = (time.perf_counter() - started) * 1000
        self.frame_times.append(now)
        polled = row['search_result']
        self.search_count += int(polled is not None)
        fps = None
        max_gap_ms = None
        if len(self.frame_times) > 1:
            fps = (len(self.frame_times) - 1) / (now - self.frame_times[0])
            max_gap_ms = float(np.diff(self.frame_times).max() * 1000)
        current = self.worker.pending
        mission = self.pipeline.mission
        telemetry = {
            'source': self.source,
            'ready': self.worker.error is None,
            'error': self.worker.error,
            'frame_age_ms': 0.0,
            'acquisition_age_ms': 0.0,
            'phase': 'goal' if mission.search_phase == 'goal' else 'balloon',
            'goal_color': mission.goal_color,
            'metrics': {
                'fps': fps,
                'max_gap_ms': max_gap_ms,
                'search_refresh_ms': None,
                'search_count': self.search_count,
                'worker_errors': self.worker.errors,
                'worker_restarts': 0,
            },
            'flight_telemetry': row['flight_telemetry'],
            'capture': {'state': 'idle'},
            'bundle': None,
        }
        return {
            'telemetry': telemetry,
            'detections': current['detections'] if current is not None else None,
            'search_phase': current['phase'] if current is not None else None,
            'search_ms': current['search_ms'] if current is not None else None,
            'search_result': polled,
            'pipeline_ms': pipeline_ms,
            'message': row['message'],
            'tracks': row['tracks'],
            'selected_track_id': row['selected_track_id'],
        }


def evaluate_photos(vision, paths):
    """Evaluate independent external bench images in both deployed search phases."""
    photos = []
    for order, (name, path) in enumerate(paths, 1):
        with Image.open(path) as original:
            oriented = ImageOps.exif_transpose(original)
            original_size = oriented.size
            image = ImageOps.contain(oriented.convert('RGB'), FRAME_SIZE, Image.Resampling.BILINEAR)
        frame = Image.new('RGB', FRAME_SIZE)
        frame.paste(image, tuple((full - crop) // 2 for full, crop in zip(FRAME_SIZE, image.size)))
        phases = {}
        for phase in ('balloon', 'goal'):
            vision.reset(phase=phase)
            phases[phase] = [vision.step(frame, now=index / 20) for index in range(3)]
        photos.append({
            'order': order,
            'filename': name,
            'input': file_identity(path),
            'oriented_size': original_size,
            'resized_size': image.size,
            'phases': phases,
        })
    return {
        'scope': 'External bench stills evaluated separately. The Pi-lens metric fields are '
                 'diagnostic outputs and have no physical interpretation for these photos. '
                 'Orange is the active round color in goal mode.',
        'preprocessing': 'EXIF transpose, RGB, bilinear contain to 320x240, centered black padding',
        'sequence': 'repeat each still three times at virtual 20 Hz, reset before each phase',
        'model_and_runtime': vision.identity,
        'photos': photos,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--balloon-model', default=BALLOON_MODEL, type=Path)
    parser.add_argument('--goal-model', default=GOAL_MODEL, type=Path)
    parser.add_argument('--lens-calibration', default=LENS_CALIBRATION, type=Path)
    parser.add_argument('photos', nargs='+', metavar='ORIGINAL_NAME=PATH')
    args = parser.parse_args()
    paths = []
    for spec in args.photos:
        name, separator, path = spec.partition('=')
        if not (name and separator and path):
            parser.error(f'Expected original filename=path, got {spec!r}')
        paths.append((name, Path(path)))
    vision = SimCameraInference(balloon_model=args.balloon_model, goal_model=args.goal_model,
                                lens_calibration=args.lens_calibration)
    report = evaluate_photos(vision, paths)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
