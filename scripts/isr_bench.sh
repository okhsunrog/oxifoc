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
#   OXIFOC_MK5_PROBE      probe-rs selector of a wired MK5 probe, or `bridge`
#                         (also any wireless selector, `tcp://cmsis-dap@HOST`
#                         or `0000:0001:HOST`): the bridge then programs the
#                         controller itself (`swd-flash`, about 20 s)
#   OXIFOC_HOST_CLI       host CLI binary (default: oxifoc-host-cli on PATH,
#                         else target/release/oxifoc-host-cli)
#   OXIFOC_BRIDGE_SERIAL  serial port of the bridge, if several are attached
#   OXIFOC_CLI_TRANSPORT  CLI transport (default usb-serial-jtag, the bridge)
#
# Summarise with scripts/isr_windows.py OUT.json...
set -euo pipefail
if [ $# -ne 3 ]; then
    sed -n '2,21p' "$0" >&2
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
bridge=0
case "${OXIFOC_MK5_PROBE:-}" in bridge | tcp://* | 0000:0001:*) bridge=1 ;; esac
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
flashed=0
if [ $bridge = 1 ]; then
    # Programmed, verified and reset by the bridge over its SWD pins.
    for attempt in 1 2; do
        if "$cli" "${cli_args[@]}" swd-flash "$elf" >> "$out.flash.log" 2>&1; then
            flashed=1; break
        fi
        echo "bridge flash failed (attempt $attempt)" >&2
        sleep 3
    done
else
    # 4 MHz SWD (erase and programming dominate; 1 MHz after a failure).
    for speed in 4000 1000 1000; do
        if probe-rs download --verify --chip $chip "${probe[@]}" --speed "$speed" "$elf" \
            >> "$out.flash.log" 2>&1; then flashed=1; break; fi
        echo "flash failed at --speed $speed" >&2
        sleep 3
    done
    if [ $flashed = 1 ]; then probe-rs reset --chip $chip "${probe[@]}" >> "$out.flash.log" 2>&1; fi
fi
if [ $flashed != 1 ]; then echo "FLASH FAILED: $elf (see $out.flash.log)" >&2; exit 3; fi
sha256sum "$elf" >> "$out.flash.log"
sleep 5

status=0
timeout 180 "$cli" "${cli_args[@]}" --json maneuver run "$maneuver" --out "$out.parquet" \
    > "$out.json" 2> "$out.log" || status=$?
windows=$(python3 -c 'import json,sys; print(len(json.load(open(sys.argv[1])).get("diag",{}).get("windows",[])))' "$out.json" 2>/dev/null || echo 0)
echo "$out: $windows diag windows, maneuver exit $status"
exit $status
