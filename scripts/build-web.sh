#!/usr/bin/env bash
# Configure, build, and stage the static web app (index.html, index.js, index.wasm).
# Requires the Emscripten SDK on PATH (source emsdk_env.sh first).

set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
build_dir="${root}/build-web"
site_dir="${root}/site"

if ! command -v emcmake >/dev/null 2>&1; then
  echo "emcmake not found. Install emsdk and run: source /path/to/emsdk/emsdk_env.sh" >&2
  exit 1
fi

emcmake cmake -S "${root}" -B "${build_dir}" \
  -DPLATFORM=Web \
  -DCMAKE_BUILD_TYPE=Release

cmake --build "${build_dir}" --parallel

mkdir -p "${site_dir}"
cp -f \
  "${build_dir}/index.html" \
  "${build_dir}/index.js" \
  "${build_dir}/index.wasm" \
  "${site_dir}/"
chmod 644 \
  "${site_dir}/index.html" \
  "${site_dir}/index.js" \
  "${site_dir}/index.wasm"

echo "Static site written to ${site_dir}"
echo "  python3 -m http.server -d ${site_dir} 8080"
echo "  vercel deploy"
