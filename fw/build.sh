#!/bin/zsh
# Build SlimeVR nRF firmware for this project's hardware.
#
#   ./build.sh tracker     ProMicro nRF52840 + stacked ICM-45686 (SPI)  -> out/tracker.uf2
#   ./build.sh receiver    Holyiot 21017 dongle                         -> out/receiver.hex
#
# Override the board with BOARD=..., e.g. BOARD=promicro_uf2/nrf52840/stackedi2c ./build.sh tracker
# Extra arguments are passed to CMake, e.g. ./build.sh tracker -DCONFIG_SENSOR_GYRO_FS=2000
set -euo pipefail

FW_DIR=${0:A:h}
cd "$FW_DIR"

target=${1:-}
[[ $# -gt 0 ]] && shift

case "$target" in
  # The magnetometer is off by default: on our sensor boards (ICM-45688-P + QMC6309) its setup fails with a
  # communication error, which stops the whole sensor from starting. Heading comes from the cameras instead.
  # To build with it on: ./build.sh tracker -DCONFIG_SENSOR_USE_MAG=y
  tracker)  app=SlimeVR-Tracker-nRF;          board=${BOARD:-promicro_uf2/nrf52840/stackedspi}; ext=uf2
            defaults=(-DCONFIG_SENSOR_USE_MAG=n -DCONFIG_ACTIVE_TIMEOUT_DELAY=1800000) ;;  # sleep after 30 min still (stock 15)
  receiver) app=SlimeVR-Tracker-nRF-Receiver; board=${BOARD:-holyiot_21017/nrf52840};           ext=hex
            defaults=() ;;
  *) echo "usage: $0 tracker|receiver [cmake args...]" >&2; exit 2 ;;
esac

source .venv/bin/activate
export ZEPHYR_TOOLCHAIN_VARIANT=zephyr
export ZEPHYR_SDK_INSTALL_DIR=${ZEPHYR_SDK_INSTALL_DIR:-$HOME/zephyr-sdk-0.17.0}

west build --board "$board" --pristine=always "$app" --build-dir "build/$target" -- \
  -DNCS_TOOLCHAIN_VERSION=NONE -DBOARD_ROOT="$FW_DIR/$app" "${defaults[@]}" "$@"

mkdir -p out
cp "build/$target/$app/zephyr/zephyr.$ext" "out/$target.$ext"
echo "Built out/$target.$ext for $board"
