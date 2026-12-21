# OxiFOC

Rust firmware for STM32 field-oriented motor control, with a desktop app,
command-line tools, and a virtual motor for testing. The firmware uses
Embassy for hardware and async tasks, and ergot for commands and telemetry.

## Get started

Enter the development environment on NixOS with `nix develop` or
`direnv allow`. The host workspace is pinned to Rust 1.100, which is also
the minimum supported version; rustup installs it on first use. Firmware
and on-target tests use a pinned nightly from their own directories.

```sh
just cli --help
just gui
just test-core
```

| Target | Build | Connection |
|---|---|---|
| [Flipsky VESC 6 MK5](docs/hw/vesc6-mk5.md) | `just build-mk5-spi` | STM32 SPI → ESP32-C5 bridge → USB Serial/JTAG |
| [Cheap FOCer 2](docs/hw/cheap-focer2-notes.md) | `just build-f405-cf2` | STM32 USB |
| [NUCLEO-G474RE + IHM08M1](docs/hw/nucleo-g474re-ihm08m1.md) | `just build-g474` | USB and UART; see the board notes for motor-stage status |
| Virtual motor | `cargo run -p oxifoc-virtual -- --help` | TCP or UDP |

On a wired MK5/C5 bench, build the host CLI once with
`cargo build --release --locked -p oxifoc-host-cli`. Use
`just cli-bridge status` to check the controller. Board wiring, flashing
and recovery are in the [MK5 guide](docs/hw/vesc6-mk5.md).
The host and motor firmware must agree on the application protocol version.

## Commission and test a motor

Run the GUI's **Detect** wizard or `just cli-bridge detect all`. Choose the
motor class, pole pairs and feedback type, and confirm both DC source limits.
For scripted runs use `--input-current-a` and `--regen-current-a` with the
values for the connected source. Use zero regeneration for a bench supply
that cannot sink current. Review the result before saving. The MK5 CLI
capture recipe `just detect-bridge CAPTURE_DIR MOTOR_CLASS` records each
stage and prints the result in JSON. It writes the setup only with
`--apply`. See the [commissioning guide](docs/commissioning.md).

The CLI exposes current, speed and throttle control. The GUI exposes
current control. The firmware also implements multi-turn position control
through the shared motor API. The [architecture guide](docs/architecture.md)
explains feedback, control and config behavior.

Use [maneuvers](maneuvers/README.md) for repeatable captures. On the MK5 the
SPI image streams Packed28 via ergot and the C5 bridge. Request the native
rate for full-rate data, or a lower rate when the analysis allows it. Check
the capture's loss counters and command acknowledgements before using it
as evidence.

`just flash-bridge` enables BLE and [wireless SWD](docs/hw/vesc6-mk5.md#wireless-swd)
on the C5 bridge.
The host uses the same controller commands over Ergot on the OxiFOC GATT
service (NUS-shaped, own UUIDs), for example
`just cli --transport ble --ble-name "Oxifoc Bridge" --wait-secs 12 status`.
For slow telemetry use `monitor --fast-hz 0`. Fast telemetry over BLE uses
15-sample blocks that each fit one notification; use USB Serial/JTAG for
native-rate captures. The bridge accepts two BLE centrals at once, for
example the remote and a laptop. Only bonded devices reach the controller
over BLE. Pair a new device through a window opened from a trusted
connection, for example over USB:
`just cli-bridge pairing open --role host --name laptop`, then confirm the
number on both sides. See [BLE pairing](docs/notes/ble-pairing.md).

## Simulate a shaft load

Run a repeatable 20 kHz simulation on the host without a board. Compare the
same [low-speed scenario](oxifoc-core/examples/scenarios/low-speed.sim)
with and without the fitted torque ripple.

```sh
for amplitude in 0 0.0174; do
    cargo run --locked -p oxifoc-core --features virtual-motor,std,storage \
        --example sim_trace -- scenario=oxifoc-core/examples/scenarios/low-speed.sim \
        cogging="$amplitude" out="speed-$amplitude.parquet"
done
uv run scripts/simplot.py speed-0.0174.parquet --panels speed,dq --out speed.png
```

CLI values override the file. Use `out=trace.csv` for text. Parquet uses
Zstd and stores the supplied arguments and FOC frequency in the footer.
Keep any external calibration JSON alongside the trace. The simulator
reports electrical speed over overlapping 200 ms windows after
`summary_from` seconds, before output decimation. The RPM target is mechanical.

The [hill scenario](oxifoc-core/examples/scenarios/hill.sim) assumes a rigid
drivetrain and a fixed bus voltage. Positive grade pulls toward negative
speed. Mass and aerodynamic drag area are per motor. See the
[argument list](oxifoc-core/examples/sim_trace.rs) for units and load steps.

For live TCP or UDP tests, `oxifoc-virtual` accepts `--load`, `--coulomb`,
`--cogging`, `--cogging-phase` and `--cogging-order`. These loads apply
to the running motor. Detection uses a separate unloaded simulation.

## Develop

Install the shared formatting hook once per clone with `just install-hooks`.
It formats staged Rust files with each crate's toolchain and edition and stages
the result. A partially staged file that needs formatting requires manual
formatting and selection of the desired hunks before committing.

```sh
just check                  # Host and device checks
cargo test --workspace      # Host tests
just test-core              # Core tests with virtual motor and HFI enabled
```

Start with the [documentation map](docs/README.md) for architecture, safety,
hardware notes, and bench evidence. Open work is tracked in the
[backlog](docs/TODO.md).

## License

Licensed under either [Apache-2.0](LICENSE-APACHE) or [MIT](LICENSE-MIT),
at your option.
