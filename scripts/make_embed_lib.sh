#!/usr/bin/env bash
# Turn a normal ArduCopter SITL build into libarducopter_embed.a:
#   - lib<vehicle>_embed.a      : the vehicle objects, `main` renamed `ap_main`
#                                  (link with --whole-archive, like waf does)
#   - lib<vehicle>_embed_libs.a : ArduPilot libraries archive, linked normally
#                                  (it also holds tools such as luac's own main,
#                                  which must NOT be pulled in)
#
# usage: make_embed_lib.sh <ardupilot-dir> <out-dir> [vehicle=ArduCopter]
set -euo pipefail
AP=${1:?ardupilot dir}; OUT=${2:?out dir}; VEH=${3:-ArduCopter}
B="$AP/build/sitl"
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
WORK=$(mktemp -d); trap 'rm -rf "$WORK"' EXIT

mapfile -t OBJS < <(find "$B/$VEH" -name '*.o' | sort)
[ ${#OBJS[@]} -gt 0 ] || { echo "no objects under $B/$VEH — build first (./waf copter)"; exit 1; }
LIBS="$B/lib/lib${VEH}_libs.a"
[ -f "$LIBS" ] || { echo "missing $LIBS"; exit 1; }

n=0
for o in "${OBJS[@]}"; do
  dst="$WORK/$(printf '%03d' $n)_$(basename "$o")"; n=$((n+1))
  if nm "$o" 2>/dev/null | grep -qE ' T main$'; then
    objcopy --redefine-sym main=ap_main "$o" "$dst"
    echo "renamed main -> ap_main in $(basename "$o")"
  else
    cp "$o" "$dst"
  fi
done

rm -f "$OUT/lib${VEH,,}_embed.a"
ar rcs "$OUT/lib${VEH,,}_embed.a" "$WORK"/*.o
cp "$LIBS" "$OUT/lib${VEH,,}_embed_libs.a"

nm "$OUT/lib${VEH,,}_embed.a" "$OUT/lib${VEH,,}_embed_libs.a" 2>/dev/null | grep -E ' T (ap_main|ap_embed_register)$' || { echo "entry points missing"; exit 1; }
ls -la "$OUT"/lib${VEH,,}_embed*.a
