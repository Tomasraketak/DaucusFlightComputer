#!/usr/bin/env bash
# One-time (idempotent) setup of arduino-cli + rp2040:rp2040 core + libraries
# needed by tools/arduino_build.sh.
set -eu

ARDUINO_HOME=${ARDUINO_HOME:-$HOME/.arduino-ariadna}
CLI_VERSION=${CLI_VERSION:-1.1.1}
mkdir -p "$ARDUINO_HOME/bin" "$ARDUINO_HOME/libs"
cd "$ARDUINO_HOME"

CLI="$ARDUINO_HOME/bin/arduino-cli"
if [ ! -x "$CLI" ]; then
    echo "== arduino-cli $CLI_VERSION"
    curl -fsSL -o cli.tgz \
        "https://github.com/arduino/arduino-cli/releases/download/v${CLI_VERSION}/arduino-cli_${CLI_VERSION}_Linux_64bit.tar.gz"
    tar -xzf cli.tgz -C bin arduino-cli
    rm -f cli.tgz
fi

CFG="$ARDUINO_HOME/cli.yaml"
cat > "$CFG" <<YAML
board_manager:
  additional_urls: [https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json]
directories:
  data: $ARDUINO_HOME/data
  downloads: $ARDUINO_HOME/dl
  user: $ARDUINO_HOME/user
YAML
A="$CLI --config-file $CFG"

echo "== arduino-pico core"
$A core update-index
$A core install rp2040:rp2040

echo "== Library Manager libraries"
$A lib update-index
$A lib install "Adafruit NeoPixel" "LoRa"

echo "== own libraries (latest main)"
for r in Voltino_TriSense_Library TriSenseINSLIB; do
    if [ -d "libs/$r/.git" ]; then
        git -C "libs/$r" pull -q --ff-only || echo "warning: could not update $r"
    else
        git clone -q --depth 1 "https://github.com/Tomasraketak/$r" "libs/$r"
    fi
done

cat > "$ARDUINO_HOME/env.sh" <<ENV
: "\${ARDUINO_CLI:=$CLI}"
: "\${ARDUINO_CONFIG:=$CFG}"
: "\${TRISENSE:=$ARDUINO_HOME/libs/Voltino_TriSense_Library}"
: "\${INSLIB:=$ARDUINO_HOME/libs/TriSenseINSLIB}"
export ARDUINO_CLI ARDUINO_CONFIG TRISENSE INSLIB
ENV

echo "== ready: $($CLI version)"
