#!/bin/bash
# Speed and output hashes of Cloudini on 64-bit ARM, with the NEON code (CLOUDINI_ARM_SIMD=ON) and without it.
# Run it on the board (e.g. NVIDIA Orin):
#
#   scripts/bench_arm.sh [data folder] [core]
#
# The data folder is DATA/v6_bench of the maintainer's machine (<id>/meta.json + frame_*.bin); without it, only
# the Hesai sample of the repository is measured. Needs git, cmake, python3, network, and GCC 10+ or Clang 11+.
# Results go to build_arm/: speed_<on|off>.jsonl (MB/s, "cloudini" is what the option changes) and
# hashes_<on|off>.txt. The hashes must be the same for ON and OFF, and as hashes_on.txt of an x86 machine
# (the script runs there too; the option does nothing).
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
DATA=${1:-$REPO/DATA/v6_bench}
CPU=${2:-$(($(nproc) - 1))}
OUT=$REPO/build_arm
mkdir -p "$OUT"

python3 - "$DATA" "$REPO" > "$OUT/manifest.txt" <<'PY'
import glob, json, os, sys
data, repo = sys.argv[1:]
for meta in sorted(glob.glob(os.path.join(data, "*", "meta.json"))):
    folder = os.path.dirname(meta)
    j = json.load(open(meta))
    print("D", os.path.basename(folder), j["point_step"], j["name"])
    for f in j["fields"]:
        print("F", f["offset"], f["type"], f["name"])
    for f in j["frames"]:
        print("C", f["width"], f["height"], os.path.join(folder, f["file"]))
print("H hesai", os.path.join(repo, "cloudini_lib", "samples", "dds_message.bin"), "Hesai sample")
PY

for simd in ON OFF; do
  name=${simd,,}
  build=$OUT/$name
  # not the ROS package of a sourced workspace: static library, vendored LZ4 and ZSTD
  cmake -S "$REPO/cloudini_lib" -B "$build" -DCMAKE_BUILD_TYPE=Release -DCLOUDINI_ARM_SIMD=$simd \
    -DCMAKE_DISABLE_FIND_PACKAGE_ament_cmake=TRUE -DCMAKE_DISABLE_FIND_PACKAGE_PCL=TRUE \
    -DCLOUDINI_BUILD_TOOLS=OFF -DCLOUDINI_BUILD_BENCHMARKS=OFF -DBUILD_TESTING=OFF
  if [[ $simd == ON && $(uname -m) == aarch64 ]] && ! grep -rq CLOUDINI_USE_SSE2NEON "$build/CMakeFiles/cloudini_lib.dir/flags.make"; then
    echo "sse2neon was not found: the ON build would measure the scalar code" >&2
    exit 1
  fi
  cmake --build "$build" --parallel "${JOBS:-4}"
  zstd_include=$(dirname "$(find "$build/_deps" "${CPM_SOURCE_CACHE:-$build/_deps}" -name zstd.h -path '*lib/zstd.h' 2>/dev/null | head -1)")
  "${CXX:-g++}" -O3 -DNDEBUG -std=gnu++20 -I"$REPO/cloudini_lib/include" -I"$zstd_include" "$REPO/scripts/readme_bench.cpp" \
    -o "$build/readme_bench" "$build"/libcloudini_lib.a "$build"/libcloudini_lz4.a "$build"/libcloudini_zstd.a -lpthread -ldl
  "$build/readme_bench" "$OUT/manifest.txt" hash > "$OUT/hashes_$name.txt"
done

# ON and OFF alternate, so that a change of the clock hits both
: > "$OUT/speed_on.jsonl"; : > "$OUT/speed_off.jsonl"
for run in 1 2; do
  for name in on off; do
    taskset -c "$CPU" "$OUT/$name/readme_bench" "$OUT/manifest.txt" "${MIN_MB:-128}" >> "$OUT/speed_$name.jsonl"
  done
done

python3 - "$OUT" <<'PY'
import json, os, sys
best = {}
for name in ("off", "on"):
    for line in open(os.path.join(sys.argv[1], f"speed_{name}.jsonl")):
        d = json.loads(line)
        for m in ("enc", "dec"):
            key = (d["id"], name, m)
            best[key] = max(best.get(key, 0), d["cloudini"][m])
print(f"{'MB/s of raw cloud, higher is better':36}{'encode off':>11}{'on':>8}{'x':>6}{'decode off':>12}{'on':>8}{'x':>6}")
for i in dict.fromkeys(k[0] for k in best):
    eo, en, do, dn = (best[i, n, m] for m in ("enc", "dec") for n in ("off", "on"))
    print(f"{i:36}{eo:11.0f}{en:8.0f}{en/eo:6.2f}{do:12.0f}{dn:8.0f}{dn/do:6.2f}")
PY
if cmp "$OUT/hashes_on.txt" "$OUT/hashes_off.txt"; then echo "hashes: ON and OFF are the same"; else exit 1; fi
