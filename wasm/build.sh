#!/usr/bin/env bash
# usage: wasm/build.sh [<out dir>] : build control.plugin.wasm, the toolkit as Simplicial's WebAssembly plugin
# (wasm/CMakeLists.txt), in paperboat's build image, pinned by digest, offline, so the module is the same bytes on every
# machine and architecture. Writes <out dir>/control.plugin.wasm (default wasm/out) and its sha256 beside it. Needs podman
# or docker; the sources it links (the optimization toolkit, OSQP and QDLDL) are fetched here, outside the container, and
# checked against their sha256. NLopt 2.11.0 is the image's, as in optimization's own wasm/build.sh.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(dirname "$here")
out=${1:-$here/out}
image=ghcr.io/paperboatlab/paperboat-runtime-wasm-build@sha256:0177b3247f9f5ca1091136e0c76555488a8711190d24734ca8348afc72d08879
# name, URL, sha256: OSQP v1.0.0, the QDLDL it clones (v0.1.8), and the optimization toolkit
deps_list="osqp-v1.0.0.tar.gz https://github.com/osqp/osqp/archive/refs/tags/v1.0.0.tar.gz dd6a1c2e7e921485697d5e7cdeeb043c712526c395b3700601f51d472a7d8e48
qdldl-v0.1.8.tar.gz https://github.com/osqp/qdldl/archive/refs/tags/v0.1.8.tar.gz ecf113fd6ad8714f16289eb4d5f4d8b27842b6775b978c39def5913f983f6daa
optimization-b4e740d.tar.gz https://github.com/paperboatlab/simplicial-toolkit-optimization/archive/b4e740dade7265bd394c0417ae2751b56f4b87c8.tar.gz af76e3ae728433c49c9a32146375449e65b309560bd00580e75426948c8dda97"
engine=${CONTAINER_ENGINE:-$(command -v podman || command -v docker)}
deps=${DEPS_DIR:-$HOME/.cache/control-wasm}
mkdir -p "$out" "$deps"
echo "$deps_list" | while read -r name url sha; do
  if [ ! -f "$deps/$name" ]; then
    curl -sSfL --retry 3 -o "$deps/$name.part" "$url"
    mv "$deps/$name.part" "$deps/$name"
  fi
  echo "$sha  $deps/$name" | sha256sum -c --quiet -
done
"$engine" run --rm --network=none -v "$root:/src:ro,z" -v "$deps:/deps:ro,z" -v "$out:/out:z" "$image" sh -euc '
  mkdir /optimization && tar -xzf /deps/optimization-b4e740d.tar.gz -C /optimization --strip-components=1
  cmake -S /src/wasm -B /build -G Ninja -DCMAKE_TOOLCHAIN_FILE="$WASI_SDK_PREFIX/share/cmake/wasi-sdk-p1.cmake" \
    -DWASI_SDK_PREFIX="$WASI_SDK_PREFIX" -DCMAKE_BUILD_TYPE=Release -DPAPERBOAT_SDK="$PAPERBOAT_SDK" \
    -DOPTIMIZATION=/optimization/engine/toolkit/optimization \
    -DOSQP_TARBALL=/deps/osqp-v1.0.0.tar.gz -DQDLDL_TARBALL=/deps/qdldl-v0.1.8.tar.gz >&2
  cmake --build /build --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-2}" >&2
  cp /build/control.plugin.wasm /out/'
sha256sum "$out/control.plugin.wasm" | cut -d' ' -f1 | tee "$out/control.plugin.wasm.sha256"
