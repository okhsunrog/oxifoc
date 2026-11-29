# Motor commissioning

Use **Detect** in the GUI or `detect all` in the CLI. Start with the
controller stopped, a secured motor that can rotate, and a configured
board/current-sense path. Select the closest motor class, confirm pole
pairs, and choose Hall or sensorless operation.

## Set the power-source limits

Enter **Input current limit** and **Regenerative current limit** in amps.
Both describe the connected DC source. Set regeneration to zero if the
supply cannot sink current. Confirm these limits again when changing from a
bench supply to a battery.

At zero the velocity loop cannot brake, and it withholds drive torque while
the rotor rolls backwards, because torque against the rotation counts as
braking. At low speed this shows as surging and a mean speed below the
target. An allowance smaller than the controller's own supply current does
not reach the source and restores both, for example on a 24 V bench supply:

```sh
just cli-bridge config set current-limits bus_regen_max=0.02
``` The motor current rating is estimated separately
from the class's allowed winding loss and the measured resistance.

The interactive CLI asks for any missing source values. In scripts,
pass both `--input-current-a` and `--regen-current-a` explicitly. Use
`just cli-bridge detect --help` for the available class and diagnostic
options.

## Measure and review

The full sequence measures resistance, inductance and flux linkage, then
calibrates Hall if selected. The resistance step uses a low-current probe
and then a differential measurement at higher current. Inductance uses
separate alignment and AC excitation. The configured source limits,
inverter protection and the temporary test policy apply throughout. Advanced
options can lower the test-current ceiling for diagnostics.

On the MK5, this recipe records the full sequence into a new output directory.

```sh
just detect-bridge CAPTURE_DIR medium-outrunner \
    --input-current-a INPUT_AMPS --regen-current-a REGEN_AMPS --pole-pairs POLE_PAIRS
```

Replace the uppercase arguments with the bench values. The JSON capture
recipe reports the measured values and proposed limits without saving.
The GUI and interactive CLI offer a review before saving. A scripted caller
can explicitly save using `--apply`.

Saving installs one drive record containing the motor model, feedback,
calibration and limits. For Hall motors, the standard feedback uses Hall at
low speed and the back-EMF observer at higher speed. Sensorless selection
uses the observer. An explicit drive current override is available at
review and remains subject to the inverter limits.

## Adjust settings after commissioning

| Group | Behavior |
|---|---|
| `drive` | `invert_direction` defines forward in rider commands. |
| `derating` | Independent forward/reverse speed ceilings and taper start, FET/motor temperature ramps and battery-cutoff/regen-overvoltage ramps. An unset (`null`) ceiling or ramp is off, e.g. `config set derating speed.max_reverse=null` or `bus_voltage.cut='{"start":40,"end":36}'`. The E-Skate profile sets duty taper start to 85%. |
| `voltage-feedforward` | Select `Disabled`, `CrossCoupling`, `BackEmf` or `Both`. |
| `motor-feedback` | Set the commissioned source and crossover band in electrical rad/s while stopped. The temporary `source` command is useful for bench A/B. |
| `pwm-config` | Choose the supported PWM frequency. The active rate changes after reboot and is reported alongside the staged value. |

The CLI's `--volatile` applies an edit in RAM. Omitting it requests
persistence, which requires a stopped controller. For example, while stopped:

```sh
just cli-bridge config get motor-feedback
just cli-bridge config set motor-feedback mode=hall blend_low=150 blend_high=300 --volatile
just cli-bridge config get pwm-config
```

## Back up and restore the configuration

```sh
just cli-bridge --json config dump > config-backup.json
just cli-bridge config import config-backup.json
```

`config import` checks the whole file against the connected firmware's
protocol version before writing anything, then persists each group and reads
it back. Groups that are `null` (nothing stored), missing from the file, or
measured at boot (`dc-offsets`) are left alone. A dump from another protocol
version must be converted first: rename the fields and write unset values as
`null`. The import writes the individual groups and installs no drive record,
so restore a commissioned drive by commissioning it again if that record
matters.

## Diagnose a sensorless start

The start sequencer keeps counters since boot and a trace of the last start,
readable without a debug probe:

```sh
just cli-bridge diag startup           # --json for scripts
```

```text
starts=1 skipped=0 caught_spinning=0 probes=1 (confirmed=1 unconfirmed=0 seeded=0) recycles=0
start #1 dir=+1 angle0=0.955 now=Inactive
    0.001s Deadshort -> Ramp vel=0.0 observer_vel=0.1 |i|=0.57 A
    0.542s Ramp -> Confirm vel=102.3 observer_vel=180.2 |i|=2.27 A
    0.543s probe confirmed: vel=301.0 angle=4.492 vs observer vel=181.2 angle=4.335 emf=(1.256, -0.303) V
```

The trace keeps the last 12 events of the start: phase changes with the
open-loop and observer velocities and the measured current, a rotor caught
spinning by the deadshort probe, each handoff-confirm probe against the
observer's claim, give-up recycles, and a sample about every half second
while the hold waits for the observer. A start that churns shows growing
`unconfirmed` and `recycles` counts and `Holding` samples whose observer
velocity or confidence never settles. `skipped` counts drives engaged while
the observer already tracked. Velocities are electrical rad/s, angles
electrical radians, times since the start began.

See the [firmware session design](notes/motor-setup-wizard.md) for the
operation contract and the [observer tuning note](notes/hall-observer-tuning.md)
for the MK5 crossover baseline.
