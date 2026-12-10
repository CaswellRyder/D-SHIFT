#!/bin/bash
# Run in a native arm64 Debian Trixie container with gcc, g++, binutils,
# cmake, ninja, git, python3 and CA certificates. Use a fresh build directory.
set -euo pipefail

fail() {
  printf '%s\n' "$1" >&2
  exit 2
}

work_dir=${1:?Pass an absolute build directory outside the checkout or under output/}
output_dir=${2:?Pass an absolute artifact directory}
container_image=${3:?Pass the digest-pinned arm64 container image reference}
[[ "$work_dir" = /* && "$output_dir" = /* ]] || fail "Build and artifact directories must be absolute"
[[ "$container_image" =~ ^[^@[:space:]]+@sha256:[0-9a-f]{64}$ ]] \
  || fail "Pass a container image reference pinned with @sha256:<64 lowercase hex digits>"
[[ "$(uname -s)" = Linux && "$(uname -m)" = aarch64 ]] || fail "Build requires native Linux aarch64"
for tool in dpkg dpkg-query getconf gcc g++ ld nm cmake ninja git python3 nproc install; do
  command -v "$tool" >/dev/null || fail "Missing required build tool: $tool"
done
[[ "$(dpkg --print-architecture)" = arm64 ]] || fail "Build requires a Debian arm64 userland"
[[ "$(getconf GNU_LIBC_VERSION)" = 'glibc 2.41' ]] || fail "Build requires glibc 2.41"

recipe_dir=$(cd "$(dirname "$0")" && pwd)
revision=72fbba3d20f4616d7312b5e2b7f79daf6e82f2fa
source_dir="$work_dir/tensorflow"
build_dir="$work_dir/build-arm64-neon"
[[ ! -e "$build_dir" && ! -L "$build_dir" ]] || fail "Build directory already exists: $build_dir"
[[ -r "$recipe_dir/release-defines.h" ]] || fail "Missing recipe header: $recipe_dir/release-defines.h"
jobs=${DTR_TFLITE_BUILD_JOBS:-$(nproc)}
[[ "$jobs" =~ ^[1-9][0-9]*$ ]] || fail "DTR_TFLITE_BUILD_JOBS must be a positive integer"
mkdir -p "$work_dir"

if [[ ! -d "$source_dir/.git" ]]; then
  git clone --depth 1 --branch v2.20.0 https://github.com/tensorflow/tensorflow.git "$source_dir"
fi
source_revision=$(git -C "$source_dir" rev-parse HEAD)
[[ "$source_revision" = "$revision" ]] \
  || fail "Expected TensorFlow v2.20.0 revision $revision, found $source_revision"
source_status=$(git -C "$source_dir" status --porcelain)
[[ -z "$source_status" ]] || fail "The NEON build requires an unmodified TensorFlow v2.20.0 source tree"
mkdir "$build_dir" || fail "Could not create fresh build directory: $build_dir"
mkdir -p "$output_dir"

# Enabling XNNPACK also loads the fp16_headers CMake package upstream.
compiler_flags="-mcpu=cortex-a53 -fPIC -fno-fast-math -include \"$recipe_dir/release-defines.h\""
cmake_flags=(
  -G Ninja
  -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
  -DTFLITE_ENABLE_XNNPACK=ON -DTFLITE_ENABLE_RUY=ON
  -DTFLITE_ENABLE_NNAPI=OFF -DTFLITE_ENABLE_GPU=OFF
  -DTFLITE_ENABLE_RESOURCE=ON -DTFLITE_ENABLE_EXTERNAL_DELEGATE=OFF
  -DTFLITE_C_BUILD_SHARED_LIBS=ON -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON
  '-DCMAKE_SHARED_LINKER_FLAGS=-Wl,--no-undefined -Wl,--strip-debug'
  "-DCMAKE_C_FLAGS=$compiler_flags" "-DCMAKE_CXX_FLAGS=$compiler_flags"
  '-DCMAKE_C_FLAGS_RELEASE=-O3 -DNDEBUG' '-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG'
)

cmake -S "$source_dir/tensorflow/lite/c" -B "$build_dir" "${cmake_flags[@]}"
cmake --build "$build_dir" --target tensorflowlite_c --parallel "$jobs"

python3 - "$source_dir" "$build_dir" "$output_dir" "$recipe_dir" "$container_image" "${cmake_flags[@]}" <<'PY'
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

source, build, output, recipe = map(Path, sys.argv[1:5])
image, *flags = sys.argv[5:]


def run(*args):
    return subprocess.check_output(args, text=True).strip()


def sha256(path):
    with path.open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def tree_sha256(root):
    digest = hashlib.sha256()
    for directory, dirs, files in os.walk(root):
        parent = Path(directory)
        dirs[:] = sorted(name for name in dirs if name != ".git")
        for name in sorted(set(dirs) | (set(files) - {".git"})):
            path = parent / name
            if path.is_symlink():
                identity = ["symlink", os.readlink(path)]
            elif path.is_file():
                identity = ["file", sha256(path)]
            else:
                continue
            record = [path.relative_to(root).as_posix(), *identity]
            digest.update(json.dumps(record).encode() + b"\n")
    return digest.hexdigest()


def dependency_receipts():
    roots = {marker.parent for marker in build.rglob(".git")}
    roots.update(path for path in build.rglob("*-src") if path.is_dir())
    # TensorFlow gives the URL-fetched FFT2D archive a custom SOURCE_DIR.
    roots.add(build / "fft2d")
    for info in build.rglob("*-urlinfo.txt"):
        for line in info.read_text().splitlines():
            if line.startswith("source_dir="):
                path = Path(line.removeprefix("source_dir=")).resolve()
                if path != build.resolve() and path.is_relative_to(build.resolve()):
                    roots.add(build / path.relative_to(build.resolve()))
    result = {}
    for path in sorted(roots):
        if not path.is_dir() or not any(path.iterdir()):
            continue
        entry = {"tree_sha256": tree_sha256(path)}
        if (path / ".git").exists():
            entry["git_revision"] = run("git", "-C", str(path), "rev-parse", "HEAD")
        result[path.relative_to(build).as_posix()] = entry
    return result


library = output / "libtensorflowlite_c.so"
candidate = build / library.name
symbols = {
    line.split()[-1].partition("@")[0]
    for line in run("nm", "-D", "--defined-only", str(candidate)).splitlines()
}
required = {
    "TfLiteTensorData", "TfLiteInterpreterOptionsAddDelegate",
    "TfLiteXNNPackDelegateOptionsDefault", "TfLiteXNNPackDelegateCreate",
    "TfLiteXNNPackDelegateDelete",
}
if missing := required - symbols:
    raise SystemExit(f"Missing dynamic exports: {', '.join(sorted(missing))}")
receipt = {
    "source_revision": run("git", "-C", str(source), "rev-parse", "HEAD"),
    "source_patch": run("git", "-C", str(source), "diff", "HEAD"),
    "patches_applied": [],
    "recipe_sha256": {
        name: sha256(recipe / name)
        for name in ["build-arm64-neon.sh", "release-defines.h"]
    },
    "target": "aarch64-linux-gnu / cortex-a53",
    "container_image_claimed": image,
    "os_release": Path("/etc/os-release").read_text(),
    "debian_packages": dict(
        line.split("\t", 1) for line in run(
            "dpkg-query", "-W", "-f=${Package}\t${Version}\n", "gcc", "g++", "binutils", "cmake",
        ).splitlines()
    ),
    "glibc": run("getconf", "GNU_LIBC_VERSION"),
    "cmake_flags": flags,
    "cmake_target": "tensorflowlite_c",
    "verified_dynamic_exports": sorted(required),
    "tools": {
        tool: run(tool, "--version").splitlines()[0]
        for tool in ("gcc", "g++", "ld", "cmake", "ninja", "git", "python3")
    },
    "dependencies": dependency_receipts(),
    "files": {library.name: sha256(candidate)},
}
run("install", "-m", "0644", str(candidate), str(library))
(output / "runtime-build.json").write_text(json.dumps(receipt, indent=2) + "\n")
print(f"{receipt['files'][library.name]}  {library}")
PY
