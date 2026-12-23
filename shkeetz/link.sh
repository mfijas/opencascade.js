#!/bin/bash
# link.sh [--quick | --reproducible] <image> <build-config folder> <output folder>
#
# Links replicad's OpenCascade wasm (step 7 of README.md) into a new output folder, log in link.log.
#   (default)        every core: the build we ship
#   --quick          every core, without the last wasm-opt pass (0.1% of the size): to try a fix, not to ship
#   --reproducible   one core, as taucad links: the same wasm every time, to check a tarball against its source
#
# taucad's link script sets BINARYEN_CORES=1, as on several cores Binaryen can number a function's locals
# differently from run to run. Editing that script would invalidate the image's cached steps, so a wrapper
# around each Binaryen tool sets the cores instead.
set -euo pipefail

mode=default
case "${1:-}" in --quick|--reproducible) mode=${1#--}; shift;; esac
if [ $# -ne 3 ] || [[ "$1" == -* ]]; then sed -n '2,7s/^# \{0,1\}//p' "$0" >&2; exit 2; fi
image=$1 config=$2 out=$3
yml=custom_build_single.yml
[ -f "$config/$yml" ] || { echo "no $yml in $config" >&2; exit 2; }
[ ! -e "$out" ] || { echo "$out exists: give a new folder, so no older build's files are taken for this one's" >&2; exit 2; }

mkdir -p "$out"
out=$(cd "$out" && pwd)
cp -R "$config/$yml" "$config/wrappers" "$out/"

in_container='
set -e
if [ "$MODE" != reproducible ]; then
  cd /emsdk/upstream/bin
  for t in wasm-opt wasm-ctor-eval wasm-metadce wasm-emscripten-finalize; do
    mv $t $t.real
    printf "#!/bin/sh\nBINARYEN_CORES=%s exec /emsdk/upstream/bin/%s.real \"\$@\"\n" "$(nproc)" $t > $t
    chmod 755 $t
  done
fi
cd /src
r=0; /opencascade.js/scripts/docker-entrypoint.sh link "$YML" || r=$?
chown -R "$OWNER" /src
exit $r'

skip=0; [ $mode = quick ] && skip=1
start=$SECONDS
echo "Linking ($mode); log: $out/link.log"
if ! docker run --rm --entrypoint bash -v "$out:/src" -w /src -e MODE=$mode -e YML=$yml -e OCJS_SKIP_WASM_OPT=$skip \
    -e OWNER="$(id -u):$(id -g)" "$image" -c "$in_container" > "$out/link.log" 2>&1; then
  tail -20 "$out/link.log" >&2; echo "The link failed" >&2; exit 1
fi
# without this line OpenCascade was compiled again from source, without the swapped objects
grep -q 'Reusing published OCCT libraries' "$out/link.log" || { echo "The image's libraries were not reused: see step 5 of README.md" >&2; exit 1; }
for f in js d.ts wasm; do [ -s "$out/replicad_single.$f" ] || { echo "no replicad_single.$f" >&2; exit 1; }; done
echo "Linked in $(( (SECONDS - start) / 60 )) min $(( (SECONDS - start) % 60 )) s"
(cd "$out" && shasum -a 256 replicad_single.{js,d.ts,wasm})
