#!/usr/bin/env bash
# ISR timing run on the MK5 bench: flash ELF, run MANEUVER with the host CLI
# and keep its report, which carries the controller's `req/diag` ISR windows
# polled during the run. Nothing attaches to the core during motion.
#
# usage: isr_bench.sh ELF MANEUVER OUT
#   ELF       image to flash (any build: the windows need no logging level)
#   MANEUVER  maneuvers/isr-timing-short.json (averages) or isr-timing.json (maxima)
#   OUT       output prefix: OUT.flash.log, OUT.json (maneuver report with
#             `diag.windows`), OUT.log (CLI stderr); the capture is OUT.parquet
#
# Environment (or a .env in the current directory):
#   OXIFOC_MK5_PROBE      probe-rs selector of the MK5 probe: a wired probe, or
#                         the bridge's wireless SWD probe
#                         (`tcp://cmsis-dap@HOST`, or the older
#                         `0000:0001:HOST`), which the script arms for the
#                         flash and disarms before the maneuver
#   OXIFOC_HOST_CLI       host CLI binary (default: oxifoc-host-cli on PATH,
#                         else target/release/oxifoc-host-cli)
#   OXIFOC_BRIDGE_SERIAL  serial port of the bridge, if several are attached
#   OXIFOC_CLI_TRANSPORT  CLI transport (default usb-serial-jtag, the bridge)
#
# Summarise with scripts/isr_windows.py OUT.json...
set -euo pipefail
if [ $# -ne 3 ]; then
    sed -n '2,22p' "$0" >&2
    exit 2
fi
elf=$1 maneuver=$2 out=$3
# .env fills in only what the environment leaves unset.
if [ -f .env ]; then
    while IFS='=' read -r k v; do
        case $k in OXIFOC_*) if [ -z "${!k:-}" ]; then export "$k=$v"; fi ;; esac
    done < .env
fi
chip=STM32F405RGTx
probe=()
if [ -n "${OXIFOC_MK5_PROBE:-}" ]; then probe=(--probe "$OXIFOC_MK5_PROBE"); fi
wireless=0
case "${OXIFOC_MK5_PROBE:-}" in tcp://* | 0000:0001:*) wireless=1; probe+=(--protocol swd) ;; esac
cli=${OXIFOC_HOST_CLI:-}
if [ -z "$cli" ]; then
    cli=$(command -v oxifoc-host-cli || echo target/release/oxifoc-host-cli)
fi
cli_args=(--transport "${OXIFOC_CLI_TRANSPORT:-usb-serial-jtag}" --wait-secs 15)
if [ -n "${OXIFOC_BRIDGE_SERIAL:-}" ]; then cli_args+=(--serial-path "$OXIFOC_BRIDGE_SERIAL"); fi
test -f "$elf" || { echo "no ELF $elf" >&2; exit 2; }
test -f "$maneuver" || { echo "no maneuver $maneuver" >&2; exit 2; }
test -x "$cli" || { echo "host CLI $cli not found; set OXIFOC_HOST_CLI" >&2; exit 2; }
mkdir -p "$(dirname "$out")"

: > "$out.flash.log"
if [ $wireless = 1 ]; then
    "$cli" "${cli_args[@]}" swd-probe arm --minutes 10 >> "$out.flash.log" 2>&1
fi
# Wired: 4 MHz SWD (erase and programming dominate; 1 MHz after a failure).
# The wireless probe runs at its own clock, so the speed is left alone.
flashed=0
for speed in 4000 1000 1000; do
    speed_args=()
    if [ $wireless = 0 ]; then speed_args=(--speed "$speed"); fi
    if probe-rs download --verify --chip $chip "${probe[@]}" "${speed_args[@]}" "$elf" \
        >> "$out.flash.log" 2>&1; then flashed=1; break; fi
    echo "flash failed${speed_args:+ at --speed $speed}" >&2
    sleep 3
done
if [ $flashed != 1 ]; then echo "FLASH FAILED: $elf (see $out.flash.log)" >&2; exit 3; fi
probe-rs reset --chip $chip "${probe[@]}" >> "$out.flash.log" 2>&1
sha256sum "$elf" >> "$out.flash.log"
if [ $wireless = 1 ]; then
    # Bit-banging SWD on the bridge delays its host traffic; keep it off
    # while the motor runs.
    "$cli" "${cli_args[@]}" swd-probe disarm >> "$out.flash.log" 2>&1
fi
sleep 5

status=0
timeout 180 "$cli" "${cli_args[@]}" --json maneuver run "$maneuver" --out "$out.parquet" \
    > "$out.json" 2> "$out.log" || status=$?
windows=$(python3 -c 'import json,sys; print(len(json.load(open(sys.argv[1])).get("diag",{}).get("windows",[])))' "$out.json" 2>/dev/null || echo 0)
echo "$out: $windows diag windows, maneuver exit $status"
exit $status
