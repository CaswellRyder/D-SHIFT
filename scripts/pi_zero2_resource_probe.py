"""Stationary Raspberry Pi resource and latency measurements. All HTTP requests are read-only."""

import argparse
import ctypes
import hashlib
import http.client
import json
import math
import os
from pathlib import Path
import platform
import re
import subprocess
import sys
import time


CAMERA = "dtr-camera-lab.service"
SERVICES = {CAMERA: True, "dtr-pi-link.service": True, "dtr-hotspot-boot.service": False}
MEM_FIELDS = ("MemTotal", "MemAvailable", "SwapTotal", "SwapFree", "CmaTotal", "CmaFree")
COUNTERS = ("MainPID", "NRestarts", "MemoryCurrent", "MemoryPeak", "OOMKills")
SERVICE_FIELDS = ("LoadState", "ActiveState", "SubState", "ControlGroup")
MAX_THREADS = 8
CGROUP_ROOT = Path("/sys/fs/cgroup")
THROTTLE_SYSFS = Path("/sys/devices/platform/soc/soc:firmware/get_throttled")
THROTTLE_WARNING = "throttle: UNAVAILABLE (vcgencmd and sysfs firmware missing/unreadable)"
FLAGS = ("under_voltage", "frequency_capped", "throttled", "soft_temperature_limit")
METRICS = ("fps", "max_gap_ms", "search_refresh_ms", "worker_errors", "worker_restarts")


def read(path):
    try:
        return Path(path).read_text(errors="replace").strip()
    except OSError:
        return None


def command(*args):
    try:
        return subprocess.check_output(args, text=True, stderr=subprocess.DEVNULL,
                                       timeout=3, env={**os.environ, "LC_ALL": "C"}).strip()
    except (OSError, subprocess.SubprocessError):
        return None


def integer(value):
    try:
        return int(value)
    except (ValueError, TypeError):
        return None


def parse_kib(raw, fields):
    values = dict.fromkeys(fields)
    for name, value in re.findall(r"^(\w+):\s*([0-9]+)\s+kB$", raw or "", re.M):
        if name in values:
            values[name] = int(value)
    return values


def parse_meminfo(raw):
    return parse_kib(raw, MEM_FIELDS)


def parse_smaps_rollup(raw):
    return parse_kib(raw, ("Pss", "Rss"))


def parse_proc_swap(smaps_raw, status_raw):
    values = parse_kib(smaps_raw, ("Swap", "SwapPss"))
    if values["Swap"] is None:
        values["Swap"] = parse_kib(status_raw, ("VmSwap",))["VmSwap"]
    return values


def parse_vmstat(raw):
    values = dict.fromkeys(("pswpin", "pswpout"))
    for name, value in re.findall(r"^(\w+)\s+(\d+)$", raw or "", re.M):
        if name in values:
            values[name] = int(value)
    return values


def parse_swapon(raw):
    if raw is None:
        return None
    rows = []
    for line in raw.splitlines():
        name, kind, size, used, priority = line.rsplit(None, 4)
        rows.append(dict(name=name, type=kind, size_bytes=int(size), used_bytes=int(used),
                         priority=int(priority)))
    return rows


def decode_throttle(mask):
    if mask is None:
        return None
    return dict(mask=mask, active=[v for i, v in enumerate(FLAGS) if mask & (1 << i)],
                sticky=[v for i, v in enumerate(FLAGS) if mask & (1 << (i + 16))])


def parse_throttled(raw):
    match = re.fullmatch(r"throttled=(0x[0-9a-fA-F]+)", (raw or "").strip())
    return decode_throttle(int(match[1], 16)) if match else None


def read_throttle():
    state = parse_throttled(command("vcgencmd", "get_throttled"))
    if state is not None:
        return state
    raw = read(THROTTLE_SYSFS)
    if re.fullmatch(r"(?:0[xX])?[0-9a-fA-F]+", raw or ""):
        return decode_throttle(int(raw, 16))
    return None


def rising_bits(states):
    masks = [state["mask"] for state in states if state is not None]
    if len(masks) < 2:
        return None
    new = 0
    for before, after in zip(masks, masks[1:]):
        new |= after & ~before
    return new


def throttle_summary(states, require, warnings, failures):
    available = bool(states) and all(state is not None for state in states)
    if not available:
        warnings.append(THROTTLE_WARNING)
        if any(before is not None and after is None for before, after in zip(states, states[1:])):
            failures.append("Throttle telemetry disappeared during sampling")
        elif require:
            failures.append("Required throttle telemetry unavailable")
    any_active = any(state["active"] for state in states if state is not None)
    if any_active:
        failures.append("Active throttle bits")
    new = rising_bits(states)
    if new:
        failures.append("New throttle bits")
    return dict(throttle_telemetry_available=available,
                throttle_status="available" if available else "unavailable",
                any_active_throttle=any_active,
                new_throttle=decode_throttle(new) if available or new else None)


def parse_pairs(raw, sep="="):
    return dict(line.split(sep, 1) for line in (raw or "").splitlines() if sep in line)


def parse_systemctl(raw):
    props = parse_pairs(raw)
    result = {key: props.get(key) or None for key in SERVICE_FIELDS}
    for key in COUNTERS:
        value = integer(props.get(key))
        result[key] = value if value is not None and 0 <= value < 2**64 - 1 else None
    return result


def cgroup_path(group):
    if group and group.startswith("/"):
        relative = Path(group.lstrip("/"))
        if relative.parts and ".." not in relative.parts:
            return CGROUP_ROOT / relative
    return None


def service_stats(unit, user):
    fields = (*SERVICE_FIELDS, *COUNTERS)
    props = parse_systemctl(command("systemctl", *(["--user"] if user else []),
                                    "show", "--property=" + ",".join(fields), "--", unit))
    path = cgroup_path(props["ControlGroup"])
    if path is not None:
        if props["OOMKills"] is None:
            events = parse_pairs(read(path / "memory.events"), " ")
            props["OOMKills"] = integer(events.get("oom_kill"))
        if props["MemoryPeak"] is None:
            props["MemoryPeak"] = integer(read(path / "memory.peak"))
    return props


def parse_children(raw):
    return [int(pid) for pid in (raw or "").split()]


def proc_parent_index(proc):
    by_parent = {}
    for path in proc.glob("[0-9]*/stat"):
        raw = read(path)
        if raw:
            # comm is parenthesized and may itself contain spaces and ')'.
            fields = raw.rpartition(")")[2].split()
            if len(fields) >= 2:
                by_parent.setdefault(integer(fields[1]), []).append(int(path.parent.name))
    return by_parent


def descendant_pids(main_pid, proc):
    pending = [main_pid] if main_pid and main_pid > 0 else []
    seen = set()
    by_parent = None
    while pending:
        pid = pending.pop()
        if pid in seen:
            continue
        root = proc / str(pid)
        if not root.is_dir():
            continue
        seen.add(pid)
        try:
            tasks = list((root / "task").iterdir())
        except OSError:
            tasks = []
        lists = [read(task / "children") for task in tasks]
        for children in lists:
            pending.extend(parse_children(children))
        if not lists or None in lists:
            if by_parent is None:
                by_parent = proc_parent_index(proc)
            pending.extend(by_parent.get(pid, []))
    return seen


def process_tree(main_pid, proc=Path("/proc"), group=None):
    path = cgroup_path(group)
    raw = read(path / "cgroup.procs") if path is not None else None
    warnings = []
    if raw is None:
        pids = descendant_pids(main_pid, proc)
    else:
        pids = set(parse_children(raw))
        # cgroup.procs lists direct members. Include delegated subgroups as well.
        for child in path.rglob("*/cgroup.procs"):
            members = read(child)
            if members is None:
                warnings.append(f"Could not read {child}")
            else:
                pids.update(parse_children(members))
    if main_pid and main_pid > 0 and not pids:
        warnings.append(f"No camera PIDs found for MainPID {main_pid}")
    rows = []
    for pid in sorted(pids):
        root = proc / str(pid)
        smaps_raw = read(root / "smaps_rollup")
        rows.append(dict(pid=pid, name=read(root / "comm"),
                         **parse_smaps_rollup(smaps_raw),
                         **parse_proc_swap(smaps_raw, read(root / "status"))))
    tree_complete = bool(rows) and not warnings
    complete = tree_complete and all(
        row["Pss"] is not None and row["Rss"] is not None for row in rows)
    swap_complete = tree_complete and all(row["Swap"] is not None for row in rows)
    return dict(processes_kib=rows, complete=complete, warnings=warnings,
                pss_kib=sum(row["Pss"] for row in rows) if complete else None,
                rss_kib=sum(row["Rss"] for row in rows) if complete else None,
                swap_kib=sum(row["Swap"] for row in rows) if swap_complete else None)


def parse_os_release(raw):
    return {k: v.strip('"') for k, v in parse_pairs(raw).items() if not k.startswith("#")}


def parse_temperature(raw):
    temp = integer(raw)
    return temp / 1000 if temp is not None else None


def board():
    return dict(model=(read("/proc/device-tree/model") or "").rstrip("\0") or None,
                os_release=parse_os_release(read("/etc/os-release")),
                uname=command("uname", "-a"), machine=platform.machine(),
                dpkg_arch=command("dpkg", "--print-architecture"), cpu_count=os.cpu_count())


def resources():
    return dict(mem_kib=parse_meminfo(read("/proc/meminfo")), vmstat=parse_vmstat(read("/proc/vmstat")),
                temperature_c=parse_temperature(read("/sys/class/thermal/thermal_zone0/temp")),
                throttle=read_throttle())


def watched_services(camera_unit):
    return {**{name: user for name, user in SERVICES.items() if name != CAMERA}, camera_unit: True}


def service_snapshot(camera_unit=CAMERA):
    services = {name: service_stats(name, user) for name, user in watched_services(camera_unit).items()}
    camera = services[camera_unit]
    return dict(**resources(), services=services,
                camera_tree=process_tree(camera["MainPID"], group=camera["ControlGroup"]))


def system_report(camera_unit=CAMERA):
    snapshot = service_snapshot(camera_unit)
    warnings = list(snapshot["camera_tree"]["warnings"])
    throttle = throttle_summary([snapshot["throttle"]], False, warnings, [])
    return dict(board=board(), **snapshot, **throttle, warnings=warnings,
                cpu0_frequency_khz=integer(read("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq")),
                swap=parse_swapon(command("swapon", "--show=NAME,TYPE,SIZE,USED,PRIO",
                                          "--bytes", "--noheadings")))


def percentiles(values):
    """Linear interpolation of order statistics, including a single observation."""
    ordered = sorted(values)
    result = {}
    for key, q in (("p50", .50), ("p95", .95), ("p99", .99), ("max", 1)):
        if not ordered:
            result[key] = None
            continue
        pos = (len(ordered) - 1) * q
        lo, hi = math.floor(pos), math.ceil(pos)
        result[key] = ordered[lo] + (ordered[hi] - ordered[lo]) * (pos - lo)
    return result


def identity(path):
    path = Path(path).resolve(strict=True)
    with path.open("rb") as f:
        digest = hashlib.file_digest(f, "sha256").hexdigest()
    return dict(path=str(path), sha256=digest)


def mapped_library(raw, address):
    for line in (raw or "").splitlines():
        parts = line.split(None, 5)
        lo, hi = (int(s, 16) for s in parts[0].split("-"))
        if lo <= address < hi and len(parts) == 6:
            return Path(parts[5])
    return None


def library_path(lib):
    # Resolve bare loader sonames using the mapping that contains the actual API symbol.
    if os.path.isabs(lib._name):
        return Path(lib._name)
    address = ctypes.cast(lib.TfLiteVersion, ctypes.c_void_p).value
    resolved = mapped_library(read("/proc/self/maps"), address)
    if resolved is not None:
        return resolved
    raise ValueError("Cannot identify loaded TFLite library. Supply --library with an absolute path.")


def synthetic_inputs(count, shape):
    import numpy as np

    rng = np.random.default_rng(42)
    if len(shape) != 4 or shape[0] != 1 or shape[3] != 3 or min(shape) <= 0:
        raise ValueError(f"Expected a [1, H, W, 3] input tensor, got {shape}")
    x, y = np.meshgrid(np.linspace(0, 1, shape[2], dtype=np.float32),
                       np.linspace(0, 1, shape[1], dtype=np.float32))
    gradient = np.stack((x, y, (x + y) / 2), axis=-1)[None]
    for _ in range(count):
        yield (gradient + rng.random(shape, dtype=np.float32)) * 127.5


def sweep_sample():
    return dict(**resources(), process_kib=parse_smaps_rollup(read("/proc/self/smaps_rollup")))


def measure_model(engine, warmup, runs, baseline):
    import numpy as np

    engine.allocate_tensors()
    input_info, = engine.get_input_details()
    output_info, = engine.get_output_details()
    times, outputs = [], []
    finite, flips, diff = True, 0, None
    for i, values in enumerate(synthetic_inputs(warmup + runs, input_info["shape"])):
        if input_info["dtype"] == np.int8:
            scale, zero = input_info["quantization"]
            values = np.clip(np.rint(values / scale + zero), -128, 127).astype(np.int8)
        engine.set_tensor(input_info["index"], values)
        start = time.perf_counter_ns()
        engine.invoke()
        elapsed = (time.perf_counter_ns() - start) / 1e6
        if i >= warmup:
            times.append(elapsed)
        logits = engine.get_tensor(output_info["index"]).astype(np.float64)
        if output_info["dtype"] == np.int8:
            scale, zero = output_info["quantization"]
            logits = (logits - zero) * scale
        good = bool(np.isfinite(logits).all())
        finite &= good
        if baseline is None:
            outputs.append(logits)
        ref = logits if baseline is None else baseline[i]
        if good and np.isfinite(ref).all():
            diff = max(diff or 0, float(np.max(np.abs(logits - ref))))
            flips += int(np.argmax(logits) != np.argmax(ref))
    return dict(invocation_ms=percentiles(times), all_outputs_finite=finite,
                max_abs_diff=diff, max_abs_logit_difference=diff, argmax_changes=flips), outputs


def sweep(args, factory=None):
    previous = os.environ.get("DTR_TFLITE_LIBRARY")
    try:
        if args.library:
            os.environ["DTR_TFLITE_LIBRARY"] = str(Path(args.library).resolve(strict=True))
        return run_sweep(args, factory)
    finally:
        if args.library:
            if previous is None:
                os.environ.pop("DTR_TFLITE_LIBRARY", None)
            else:
                os.environ["DTR_TFLITE_LIBRARY"] = previous


def run_sweep(args, factory):
    if factory is None:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
        from dtr.native_tflite import Interpreter
        factory = Interpreter
    models = {name: identity(path) for name, path in
              (("balloon", args.balloon_model), ("goal", args.goal_model))}
    report = dict(board=board(), models=models, warmup=args.warmup, runs=args.runs,
                  seed=42, max_abs_diff_limit=args.max_abs_diff, measurements=[], failures=[], warnings=[])
    states = []
    for name, model in models.items():
        baseline = None
        for threads in dict.fromkeys([1, *args.threads]):
            before = sweep_sample()
            engine = factory(model_path=model["path"], num_threads=threads)
            try:
                if "library" not in report:
                    report["library"] = dict(**identity(library_path(engine.lib)),
                                             TfLiteVersion=engine.version)
                metrics, outputs = measure_model(engine, args.warmup, args.runs, baseline)
                if baseline is None:
                    baseline = outputs
                after = sweep_sample()
            finally:
                engine.close()
            states.extend((before["throttle"], after["throttle"]))
            report["measurements"].append(dict(model=name, threads=threads, before=before,
                                               after=after, **metrics))
            diff = metrics["max_abs_diff"]
            if (not metrics["all_outputs_finite"] or diff is None
                    or diff > args.max_abs_diff or metrics["argmax_changes"]):
                report["failures"].append(
                    f"{name} at {threads} threads failed output parity "
                    f"(all_outputs_finite={metrics['all_outputs_finite']}, max_abs_diff={diff}, "
                    f"limit={args.max_abs_diff}, argmax_changes={metrics['argmax_changes']})")
    report.update(throttle_summary(states, args.require_throttle, report["warnings"], report["failures"]))
    return report


def loopback_url(value):
    match = re.fullmatch(r"http://(?:127\.0\.0\.1|localhost):([0-9]{1,5})", value)
    if match and 1 <= int(match[1]) <= 65535:
        return "127.0.0.1", int(match[1])
    raise argparse.ArgumentTypeError("expected http://127.0.0.1:<port> or http://localhost:<port>")


def http_sample(origin, endpoint):
    # Direct numeric loopback connection: no system proxies, DNS or redirect following.
    conn = http.client.HTTPConnection(*origin, timeout=3)
    start = time.perf_counter_ns()
    try:
        conn.request("GET", endpoint)
        response = conn.getresponse()
        if response.status != 200:
            raise ValueError(f"HTTP {response.status}")
        body = response.read()
        elapsed = (time.perf_counter_ns() - start) / 1e6
        data = json.loads(body)
        if not isinstance(data, dict):
            raise ValueError("expected a JSON object")
        return data, elapsed
    finally:
        conn.close()


def observe_requests(origin, preview):
    row = dict(errors=[])
    if preview:
        try:
            state, row["state_ms"] = http_sample(origin, "/api/state")
            row["preview_frame_returned"] = bool(state.get("frame"))
        except (OSError, http.client.HTTPException, ValueError) as exc:
            row["errors"].append(f"/api/state: {exc}")
    try:
        data, row["telemetry_ms"] = http_sample(origin, "/api/telemetry")
        metrics = data.get("metrics")
        if not isinstance(metrics, dict):
            raise ValueError("missing metrics")
        for key in (*METRICS, "frame_age_ms"):
            if key in METRICS and key not in metrics:
                row["errors"].append(f"/api/telemetry: missing {key}")
            value = data.get(key) if key == "frame_age_ms" else metrics.get(key)
            if key in ("worker_errors", "worker_restarts"):
                if type(value) is not int or value < 0:
                    raise ValueError(f"invalid {key}")
            if value is not None and (type(value) not in (float, int) or not math.isfinite(value)):
                raise ValueError(f"invalid {key}")
            row[key] = value
        search_count = metrics.get("search_count")
        if "search_count" not in metrics:
            row["errors"].append("/api/telemetry: missing search_count")
        elif type(search_count) is not int or search_count < 0:
            row["errors"].append("/api/telemetry: invalid search_count")
        else:
            row["search_count"] = search_count
        row["ready"] = data.get("ready")
        row["app_error"] = data.get("error")
        if "ready" not in data:
            row["errors"].append("/api/telemetry: missing ready")
        elif row["ready"] is not True:
            row["errors"].append(f"/api/telemetry: ready={row['ready']!r}")
        if "error" not in data:
            row["errors"].append("/api/telemetry: missing error")
        elif row["app_error"] is not None:
            row["errors"].append(f"/api/telemetry: error={row['app_error']!r}")
        if row["frame_age_ms"] is None:
            row["errors"].append("/api/telemetry: missing frame_age_ms")
        elif row["frame_age_ms"] < 0:
            row["errors"].append("/api/telemetry: invalid frame_age_ms")
            row["frame_age_ms"] = None
    except (OSError, http.client.HTTPException, ValueError) as exc:
        row["errors"].append(f"/api/telemetry: {exc}")
    return row


def values(rows, *keys):
    result = []
    for row in rows:
        value = row
        for key in keys:
            value = value.get(key) if isinstance(value, dict) else None
        if value is not None:
            result.append(value)
    return result


def counter_delta(samples):
    if len(samples) < 2:
        return None
    # A counter reset cannot cancel an increment seen in an earlier sample.
    return sum(b - a if b >= a else b for a, b in zip(samples, samples[1:]))


def summarize_watch(rows, camera_unit, require_throttle):
    def delta(*keys):
        return counter_delta(values(rows, *keys))

    service_counts = {}
    failures = [e for r in rows for e in r["errors"]]
    warnings = []
    for row in rows:
        camera = row["services"].get(camera_unit, {})
        for key, expected in (("LoadState", "loaded"), ("ActiveState", "active")):
            if camera.get(key) != expected:
                failures.append(f"{camera_unit} {key}={camera.get(key) or 'unavailable'} (expected {expected})")
        if (camera.get("MainPID") or 0) <= 0:
            failures.append(f"{camera_unit} MainPID={camera.get('MainPID')} (expected a positive PID)")
        warnings.extend(row["camera_tree"].get("warnings", []))
    for name in watched_services(camera_unit):
        counts = {}
        for key in ("OOMKills", "NRestarts"):
            series = values(rows, "services", name, key)
            counts[key + "_delta"] = counter_delta(series)
            if counts[key + "_delta"] or any(b < a for a, b in zip(series, series[1:])):
                failures.append(f"{name} {key} changed")
        pids = values(rows, "services", name, "MainPID")
        if len(set(pids)) > 1:
            failures.append(f"{name} MainPID changed")
        counts["MemoryPeak_bytes"] = max(values(rows, "services", name, "MemoryPeak"), default=None)
        service_counts[name] = counts
    throttle = throttle_summary([row["throttle"] for row in rows], require_throttle, warnings, failures)
    summary = dict(telemetry_ms=percentiles(values(rows, "telemetry_ms")),
                   state_ms=percentiles(values(rows, "state_ms")),
                   fps=percentiles(values(rows, "fps")), services=service_counts,
                   lowest_MemAvailable_kib=min(values(rows, "mem_kib", "MemAvailable"), default=None),
                   lowest_CmaFree_kib=min(values(rows, "mem_kib", "CmaFree"), default=None),
                   peak_camera_pss_kib=max(values(rows, "camera_tree", "pss_kib"), default=None),
                   peak_camera_swap_kib=max(values(rows, "camera_tree", "swap_kib"), default=None),
                   search_count_delta=counter_delta(values(rows, "search_count")),
                   pswpin_delta=delta("vmstat", "pswpin"), pswpout_delta=delta("vmstat", "pswpout"),
                   peak_temperature_c=max(values(rows, "temperature_c"), default=None),
                   **throttle)
    for key in ("worker_errors", "worker_restarts"):
        series = values(rows, key)
        summary[key + "_delta"] = counter_delta(series)
        if summary[key + "_delta"] or any(b < a for a, b in zip(series, series[1:])):
            failures.append(f"{key} changed")
    for key in ("max_gap_ms", "frame_age_ms", "search_refresh_ms"):
        summary[key] = max(values(rows, key), default=None)
    return summary, list(dict.fromkeys(failures)), list(dict.fromkeys(warnings))


def watch(args):
    start = next_tick = time.monotonic()
    rows = []
    while True:
        now = time.monotonic()
        elapsed = now - start
        phase = "baseline"
        if args.exercise_preview:
            if elapsed >= 2 * args.duration / 3:
                phase = "disconnected"
            elif elapsed >= args.duration / 3:
                phase = "state_polling"
        observation = observe_requests(args.url, phase == "state_polling")
        rows.append(dict(elapsed_s=elapsed, phase=phase, **observation, **service_snapshot(args.camera_unit)))
        if elapsed >= args.duration:
            break
        next_tick += args.interval
        now = time.monotonic()
        if next_tick < now:
            next_tick += math.ceil((now - next_tick) / args.interval) * args.interval
        time.sleep(max(0, min(next_tick, start + args.duration) - now))
    summary, failures, warnings = summarize_watch(rows, args.camera_unit, args.require_throttle)
    phases = {}
    for phase in dict.fromkeys(r["phase"] for r in rows):
        sub = [r for r in rows if r["phase"] == phase]
        phases[phase] = dict(samples=len(sub), telemetry_ms=percentiles(values(sub, "telemetry_ms")),
                             state_ms=percentiles(values(sub, "state_ms")), fps=percentiles(values(sub, "fps")),
                             preview_frames_returned=sum(values(sub, "preview_frame_returned")),
                             peak_camera_pss_kib=max(values(sub, "camera_tree", "pss_kib"), default=None))
    if args.exercise_preview and "state_polling" not in phases:
        failures.append("No sample reached the preview polling window")
    return dict(samples=rows, summary=summary, phases=phases, failures=failures,
                warnings=warnings, camera_unit=args.camera_unit,
                duration_s=args.duration, interval_s=args.interval, exercise_preview=args.exercise_preview)


def positive_seconds(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("expected a finite number greater than zero")
    return value


def thread_list(text):
    try:
        counts = [int(s) for s in text.split(",")]
        if min(counts) < 1 or max(counts) > MAX_THREADS:
            raise ValueError
        return counts
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"expected comma-separated thread counts in 1..{MAX_THREADS}") from exc


def display_watch(report):
    def fmt(value):
        return "unavailable" if value is None else f"{value:.2f}"
    print(f"{'Phase':<16} {'Samples':>7} {'HTTP p50 ms':>13} {'HTTP p95 ms':>13} {'FPS p50':>12}")
    for phase, data in report["phases"].items():
        print(f"{phase:<16} {data['samples']:>7} {fmt(data['telemetry_ms']['p50']):>13} "
              f"{fmt(data['telemetry_ms']['p95']):>13} {fmt(data['fps']['p50']):>12}")
    summary = report["summary"]
    latency = summary["telemetry_ms"]
    print(f"Telemetry p99 / max (ms) {fmt(latency['p99'])} / {fmt(latency['max'])}   "
          f"Max frame age / gap / search refresh (ms) {fmt(summary['frame_age_ms'])} / "
          f"{fmt(summary['max_gap_ms'])} / {fmt(summary['search_refresh_ms'])}")
    print(f"Peak camera tree PSS (KiB) {fmt(summary['peak_camera_pss_kib'])}   "
          f"Lowest available RAM (KiB) {fmt(summary['lowest_MemAvailable_kib'])}   "
          f"Peak CPU temperature (C) {fmt(summary['peak_temperature_c'])}")
    print(f"Lowest CmaFree (KiB) {fmt(summary['lowest_CmaFree_kib'])}   "
          f"Swap pages in / out (delta) {fmt(summary['pswpin_delta'])} / {fmt(summary['pswpout_delta'])}")
    mask = summary["new_throttle"]
    print(f"Worker errors / restarts (delta) {fmt(summary['worker_errors_delta'])} / "
          f"{fmt(summary['worker_restarts_delta'])}   New throttle bits "
          f"{hex(mask['mask']) if mask is not None else 'unavailable'}")
    print(f"{'Service':<26} {'Peak bytes':>13} {'OOM delta':>12} {'Restart delta':>15}")
    for name, counts in summary["services"].items():
        print(f"{name:<26} {fmt(counts['MemoryPeak_bytes']):>13} "
              f"{fmt(counts['OOMKills_delta']):>12} {fmt(counts['NRestarts_delta']):>15}")
    print("Observed failures:", ", ".join(dict.fromkeys(report["failures"])) or "none")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="write the full JSON report")
    commands = parser.add_subparsers(dest="mode", required=True)
    system = commands.add_parser("system", help="snapshot board, service and process-tree resources")
    tflite = commands.add_parser("tflite-sweep", help="time synthetic native TFLite inference")
    watcher = commands.add_parser("service-watch", help="observe the local camera recorder")
    for sub in (system, tflite, watcher):
        sub.add_argument("--out", type=Path, default=argparse.SUPPRESS, help="write the full JSON report")
    for sub in (system, watcher):
        sub.add_argument("--camera-unit", default=CAMERA, help="camera systemd user unit (default: %(default)s)")
    for sub in (tflite, watcher):
        sub.add_argument("--require-throttle", action="store_true",
                         help="fail if any firmware throttle sample is unavailable")
    tflite.add_argument("--balloon-model", type=Path, required=True)
    tflite.add_argument("--goal-model", type=Path, required=True)
    tflite.add_argument("--library", type=Path, help="use the service's DTR_TFLITE_LIBRARY path, e.g. "
                        "/home/pacman/flight-lab-practice-20261109/runtime/libtensorflowlite_c.so")
    tflite.add_argument("--max-abs-diff", type=float, default=1e-5,
                        help="maximum absolute logit difference from one thread (default: %(default)s)")
    tflite.add_argument("--threads", type=thread_list, default="1,2,3,4")
    tflite.add_argument("--warmup", type=int, default=5)
    tflite.add_argument("--runs", type=int, default=40)
    watcher.add_argument("--url", type=loopback_url, default="http://127.0.0.1:8771")
    watcher.add_argument("--duration", type=positive_seconds, default=60)
    watcher.add_argument("--interval", type=positive_seconds, default=1.0)
    watcher.add_argument("--exercise-preview", action="store_true",
                         help="poll /api/state in the middle third, then disconnect")
    args = parser.parse_args(argv)
    if args.mode == "system":
        report = system_report(args.camera_unit)
    elif args.mode == "tflite-sweep":
        if args.warmup < 0 or args.runs < 1:
            parser.error("warmup must be nonnegative and runs must be positive")
        if not math.isfinite(args.max_abs_diff) or args.max_abs_diff < 0:
            parser.error("--max-abs-diff must be finite and nonnegative")
        report = sweep(args)
    else:
        report = watch(args)
    encoded = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        args.out.write_text(encoded + "\n")
    if args.mode == "service-watch":
        display_watch(report)
    else:
        print(encoded)
    for warning in report.get("warnings", []):
        print(warning, file=sys.stderr)
    return int(bool(report.get("failures")))


if __name__ == "__main__":
    sys.exit(main())
