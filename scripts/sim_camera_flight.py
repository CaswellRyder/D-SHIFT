"""Run the paired XIAO dry-run test with a moving camera and frozen Pi inference.

From the repository root, run:
    .venv/bin/python -m scripts.sim_camera_flight --output /tmp/new-camera-flight

Use --serve to run only the loopback physics/camera service for a distributed test.
The paired runner requires a race-enabled Go toolchain, cgo, and a GNU- or
Clang-compatible C++17 host compiler. Linux WSL and macOS run the host sketch.
"""
import argparse
from dataclasses import asdict, replace
import hashlib
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import subprocess
import sys
import threading
import time

from scripts.sim_blimp_plant import (
    BlimpPlant,
    FUNNEL_FROM_DECK_M,
    centerline_parameters,
    departure_balloons,
    nominal_square_goal,
    nominal_yellow_triangle,
)
from scripts.sim_camera_inference import ROOT, SimCameraInference


SCENE_TARGETS = {
    'green': 'green_balloon',
    'purple': 'purple_balloon',
    'yellow-square': 'yellow_square',
    'yellow-triangle-down': 'yellow_triangle',
    'yellow-triangle-up': 'yellow_triangle',
}


def json_bytes(value):
    return json.dumps(value, allow_nan=False, separators=(',', ':')).encode()


class Experiment:
    def __init__(self, out, scene, bundle=None, *, camera_mount=None, esc_1d=False):
        self.out = out
        assets = {}
        if bundle is not None:
            assets = dict(balloon_model=bundle / 'models/balloon.tflite',
                          goal_model=bundle / 'models/goal.tflite',
                          lens_calibration=bundle / 'configs/lens-calibration.json',
                          camera_mount=bundle / 'configs/camera_mount.json',
                          target_sizes=bundle / 'configs/target_sizes.json')
        if camera_mount is not None:
            assets['camera_mount'] = camera_mount
        phase = 'goal' if scene.startswith('yellow-') else 'balloon'
        self.vision = SimCameraInference(source='camera', phase=phase,
                                         goal_color='yellow' if phase == 'goal' else 'orange',
                                         **assets)
        out.mkdir(parents=True, exist_ok=True)
        (out / 'frames').mkdir()
        self.esc_profile = '1d' if esc_1d else '3d'
        # Place the level funnel at the fixture suite's (0, 0, 1.5) world datum.
        fx, fy, fz = FUNNEL_FROM_DECK_M
        self.plant = BlimpPlant(centerline_parameters(signed_outputs=not esc_1d),
                                position_m=(-fx, fy, 1.5 - fz))
        self.balloons = departure_balloons()
        self.goals = ()
        if scene == 'purple':
            left, right = self.balloons
            self.balloons = (replace(left, color=right.color), replace(right, color=left.color))
        elif phase == 'goal':
            fixtures = {
                'yellow-square': lambda: nominal_square_goal('yellow'),
                'yellow-triangle-down': lambda: nominal_yellow_triangle(point_down=True),
                'yellow-triangle-up': lambda: nominal_yellow_triangle(point_down=False),
            }
            self.goals = (fixtures[scene](),)
            self.balloons = ()
        self.telemetry = {}
        self.fixture = self.goals[0] if self.goals else self.balloons[0]
        self.fixture_label = SCENE_TARGETS[scene]
        self.acquired = self.completed = 0.
        manifest = dict(
            scene=scene, esc_profile=self.esc_profile,
            vision=self.vision.identity, plant=asdict(self.plant.params),
            funnel_from_deck_dtr_m=FUNNEL_FROM_DECK_M,
            goals=[asdict(goal) for goal in self.goals],
            balloons=[asdict(b) for b in self.balloons],
            scope='Synthetic onboard RGB. The test supplies sampled outputs from the selected ESC profile. '
                  'Source camera denotes the simulated sensor on the isolated Pi link.',
            clocks='Plant, reported FPS and tracker use fixed simulation steps. Frame age, '
                   'controller leases and host computation use wall-clock monotonic time.',
        )
        (out / 'inputs.json').write_text(json.dumps(manifest, indent=2) + '\n')
        self.step([0, 0, 0, 0], 0.)

    def step(self, outputs, dt):
        state = self.plant.step(outputs, dt)
        mapping = self.vision.mapping
        image = self.plant.render(lens=mapping.lens, mount=mapping.geometry.mount,
                                  mount_datum_m=FUNNEL_FROM_DECK_M,
                                  balloons=self.balloons, goals=self.goals)
        acquired = time.monotonic()
        result = self.vision.step(image, now=state['time_s'])
        completed = time.monotonic()
        if not result['telemetry']['ready']:
            raise RuntimeError(f"camera inference failed: {result['telemetry']['error']}")
        seq = result['message']['seq']
        pixels = hashlib.sha256(image.tobytes()).hexdigest()
        # Keep world pose out of the vision pipeline and production telemetry.
        response = dict(frame_id=seq, frame_sha256=pixels, plant=state, esc_profile=self.esc_profile,
                        truth=dict(label=self.fixture_label, **self.plant.fixture_truth(
                            self.fixture, steering_datum_m=FUNNEL_FROM_DECK_M)))
        image.save(self.out / 'frames' / f'{seq:05d}.png')
        row = dict(**response, outputs=outputs, dt=dt,
                   message=result['message'], selected_track_id=result['selected_track_id'],
                   detections=result['detections'], search_ms=result['search_ms'],
                   merged_search_frame_time_s=(result['search_result'] or {}).get('frame_time'),
                   pipeline_ms=result['pipeline_ms'])
        with (self.out / 'frames.jsonl').open('a') as log:
            log.write(json_bytes(row).decode() + '\n')
        self.telemetry, self.acquired, self.completed = result['telemetry'], acquired, completed
        return response

    def camera(self):
        now = time.monotonic()
        return dict(self.telemetry, frame_age_ms=(now - self.completed) * 1000,
                    acquisition_age_ms=(now - self.acquired) * 1000)


def handler(experiment):
    class CameraAPI(BaseHTTPRequestHandler):
        def respond(self, status, payload):
            data = json_bytes(payload)
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == '/api/telemetry':
                return self.respond(200, experiment.camera())
            self.send_error(404)

        def do_POST(self):
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 < size <= 1024:
                    raise ValueError('expected a small JSON body')
                body = json.loads(self.rfile.read(size))
                if self.path != '/step':
                    return self.send_error(404)
                if type(body['dt']) not in (int, float) or not 0 < body['dt'] <= 1:
                    raise ValueError('step must be in (0, 1] seconds')
                self.respond(200, experiment.step(body['outputs'], body['dt']))
            except (KeyError, ValueError, TypeError) as error:
                self.respond(400, {'error': str(error)})
            except (RuntimeError, OSError, ArithmeticError) as error:
                experiment.telemetry = {'ready': False, 'source': 'camera', 'error': str(error)}
                self.respond(500, {'error': str(error)})

        def log_message(self, *_):
            pass

    return CameraAPI


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--serve', action='store_true')
    parser.add_argument('--scene', choices=SCENE_TARGETS, default='green')
    parser.add_argument('--pi-bundle', type=Path,
                        help='Extracted Pi Bundle containing models/ and configs/.')
    parser.add_argument('--port', type=int, default=0)
    parser.add_argument('--camera-mount', type=Path)
    parser.add_argument('--esc-1d', action='store_true')
    parser.add_argument('--auto-feedback', action='store_true',
                        help='Test the initial vertical AUTO response for the selected ESC profile '
                             '(yellow-triangle-* scenes, no --serve).')
    args = parser.parse_args()
    if args.auto_feedback and (args.serve or not args.scene.startswith('yellow-triangle-')):
        parser.error('--auto-feedback requires a triangle scene and the built-in test runner')
    experiment = Experiment(args.output, args.scene, args.pi_bundle,
                            camera_mount=args.camera_mount, esc_1d=args.esc_1d)
    with HTTPServer(('127.0.0.1', args.port), handler(experiment)) as server:
        url = f'http://127.0.0.1:{server.server_port}'
        print(f'Camera and dynamics ready at {url}', flush=True)
        if args.serve:
            server.serve_forever()
            return 0
        worker = threading.Thread(target=server.serve_forever)
        worker.start()
        try:
            test = 'TestPairedTriangleAutoFeedback' if args.auto_feedback else 'TestPairedPiXIAOCameraDynamics'
            command = ['go', 'test', '-race', '-tags', 'paired_sim', './pibridge', '-count=1',
                       '-run', '^' + test + '$', '-v', '-args',
                       '-camera-plant-url', url, '-camera-target', SCENE_TARGETS[args.scene]]
            if args.esc_1d:
                command.append('-camera-esc-1d')
            if args.auto_feedback:
                command.append('-camera-triangle-auto')
            if args.scene.startswith('yellow-triangle-'):
                command += ['-camera-triangle-apex', args.scene.rsplit('-', 1)[1]]
            with (args.output / 'paired.log').open('w') as log:
                run = subprocess.run(command, cwd=ROOT / 'network', stdout=log,
                                     stderr=subprocess.STDOUT, timeout=150, check=False)
            print((args.output / 'paired.log').read_text())
            return run.returncode
        finally:
            server.shutdown()
            worker.join()


if __name__ == '__main__':
    sys.exit(main())
