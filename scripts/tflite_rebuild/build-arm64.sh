#!/bin/bash
# Run in a native arm64 Debian Trixie container with gcc, g++, cmake, ninja,
# git, python3 and CA certificates. Pass the container's digest-pinned image.
set -euo pipefail

work_dir=${1:?Pass an absolute build directory outside the checkout or under output/}
output_dir=${2:?Pass an absolute artifact directory}
container_image=${3:?Pass the digest-pinned arm64 container image reference}
[[ "$work_dir" = /* && "$output_dir" = /* && "$container_image" =~ @sha256:[0-9a-f]{64}$ ]]
[[ "$(uname -s)" = Linux && "$(uname -m)" = aarch64 ]]
[[ "$(dpkg --print-architecture)" = arm64 && "$(getconf GNU_LIBC_VERSION)" = 'glibc 2.41' ]]

recipe_dir=$(cd "$(dirname "$0")" && pwd)
revision=72fbba3d20f4616d7312b5e2b7f79daf6e82f2fa
source_dir="$work_dir/tensorflow"
build_dir="$work_dir/build-arm64"
mkdir -p "$work_dir" "$output_dir"

if [[ ! -d "$source_dir/.git" ]]; then
  git clone --depth 1 --branch v2.20.0 https://github.com/tensorflow/tensorflow.git "$source_dir"
fi
[[ "$(git -C "$source_dir" rev-parse HEAD)" = "$revision" ]]

for name in xnnpack-disabled fp16-cpu-headers; do
  patch="$recipe_dir/$name.patch"
  if git -C "$source_dir" apply --check "$patch" 2>/dev/null; then
    git -C "$source_dir" apply "$patch"
  else
    git -C "$source_dir" apply --reverse --check "$patch"
  fi
  printf 'Applied patch: %s\n' "$name.patch"
done

compiler_flags="-march=armv8-a -fPIC -fno-fast-math -include \"$recipe_dir/release-defines.h\""
cmake_flags=(
  -G Ninja
  -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
  -DTFLITE_ENABLE_XNNPACK=OFF -DTFLITE_ENABLE_RUY=OFF
  -DTFLITE_ENABLE_NNAPI=OFF -DTFLITE_ENABLE_GPU=OFF
  -DTFLITE_ENABLE_RESOURCE=ON -DTFLITE_ENABLE_EXTERNAL_DELEGATE=OFF
  -DTFLITE_C_BUILD_SHARED_LIBS=ON -DCMAKE_POSITION_INDEPENDENT_CODE=ON
  '-DCMAKE_SHARED_LINKER_FLAGS=-Wl,--no-undefined -Wl,--strip-debug'
  "-DCMAKE_C_FLAGS=$compiler_flags" "-DCMAKE_CXX_FLAGS=$compiler_flags"
  '-DCMAKE_C_FLAGS_RELEASE=-O3 -DNDEBUG' '-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG'
)

cmake -S "$source_dir/tensorflow/lite/c" -B "$build_dir" "${cmake_flags[@]}"
cmake --build "$build_dir" --target tensorflowlite_c --parallel "${DTR_TFLITE_BUILD_JOBS:-$(nproc)}"
install -m 0644 "$build_dir/libtensorflowlite_c.so" "$output_dir/libtensorflowlite_c.so"

python3 - "$source_dir" "$build_dir" "$output_dir" "$recipe_dir" "$container_image" "${cmake_flags[@]}" <<'PY'
import hashlib
import json
from pathlib import Path
import subprocess
import sys

source, build, output, recipe = map(Path, sys.argv[1:5])
image, *flags = sys.argv[5:]


def run(*args):
    return subprocess.check_output(args, text=True).strip()


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


patches = ["xnnpack-disabled.patch", "fp16-cpu-headers.patch"]
library = output / "libtensorflowlite_c.so"
receipt = {
    "source_revision": run("git", "-C", str(source), "rev-parse", "HEAD"),
    "source_patch": run("git", "-C", str(source), "diff", "HEAD"),
    "patches_applied": patches,
    "recipe_sha256": {
        name: sha256(recipe / name)
        for name in ["build-arm64.sh", "release-defines.h", *patches]
    },
    "target": "aarch64-linux-gnu / armv8-a",
    "container_image": image,
    "container_image_digest": image.split("@", 1)[1],
    "glibc": run("getconf", "GNU_LIBC_VERSION"),
    "cmake_flags": flags,
    "cmake_target": "tensorflowlite_c",
    "tools": {
        tool: run(tool, "--version").splitlines()[0]
        for tool in ("gcc", "g++", "ld", "cmake", "ninja", "git", "python3")
    },
    "dependencies": {
        path.name: run("git", "-C", str(path), "rev-parse", "HEAD")
        for path in sorted(build.iterdir())
        if (path / ".git").exists()
    },
    "files": {library.name: sha256(library)},
}
(output / "runtime-build.json").write_text(json.dumps(receipt, indent=2) + "\n")
print(f"{receipt['files'][library.name]}  {library}")
PY
