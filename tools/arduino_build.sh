#!/usr/bin/env bash
# Compile every Daucus sketch with the real Arduino toolchain (arduino-cli +
# arduino-pico core), matching Arduino IDE preprocessing & build flags.
set -u
cd "$(dirname "$0")/.."

ENV_SH="${ARDUINO_HOME:-$HOME/.arduino-ariadna}/env.sh"
[ -f "$ENV_SH" ] && . "$ENV_SH"

CLI=${ARDUINO_CLI:-arduino-cli}
[ -n "${ARDUINO_CONFIG:-}" ] && CLI="$CLI --config-file $ARDUINO_CONFIG"
LIBS=()
for d in "${TRISENSE:-}" "${INSLIB:-}"; do
    [ -n "$d" ] && LIBS+=(--library "$d")
done

XIAO_FS=rp2040:rp2040:seeed_xiao_rp2350:flash=2097152_1048576
XIAO=rp2040:rp2040:seeed_xiao_rp2350
PICO2=rp2040:rp2040:rpipico2

SKETCHES="
Daucus_FC            $XIAO_FS  -
Daucus_FC            $XIAO_FS  -DDAUCUS_USE_INSLIB=0
Experiment_Flutter   $XIAO     -
Ground_Receiver      $PICO2    -
Ground_Receiver      $XIAO     -DRECEIVER_BOARD_DAUCUS=1
"

fail=0; n=0
while read -r dir fqbn flags; do
    [ -z "$dir" ] && continue
    [ $# -gt 0 ] && [[ "$dir" != *"$1"* ]] && continue
    n=$((n + 1))
    extra=()
    label="$dir"
    if [ "$flags" != "-" ]; then
        extra=(--build-property "compiler.cpp.extra_flags=$flags")
        label="$dir ($flags)"
    fi
    if out=$($CLI compile --fqbn "$fqbn" "${LIBS[@]}" "${extra[@]}" --warnings default "$dir" 2>&1); then
        echo "OK    $label  [$fqbn]  $(echo "$out" | grep -o 'Sketch uses [0-9]* bytes' | grep -o '[0-9]*') B flash"
    else
        echo "FAIL  $label  [$fqbn]"
        echo "$out" | grep -E "error|Error" | head -25 | sed 's/^/      /'
        fail=$((fail + 1))
    fi
done <<< "$SKETCHES"

echo "$((n - fail)) of $n sketches compiled"
[ $fail -eq 0 ]
