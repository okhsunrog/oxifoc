# Protocol versioning & compatibility — design notes

Status: **application bootstrap implemented in ICD v3**. The ergot-side L1 and
introspection ideas below remain future work. Cross-repo (some of this lands in
[ergot](https://github.com/okhsunrog/ergot), some in oxifoc). Captured so it is
not forgotten.

## 0. Current fail-closed bootstrap (ICD v3)

`HardwareInfoEndpoint` is now the deliberately frozen bootstrap endpoint. Its
response begins with a fixed `OXIC` magic, exact `proto_version`, capability
bits, and reserved bytes. The complete struct shape must remain stable so its
schema-derived ergot key remains reachable after later semantic ICD changes.
Optional future behavior consumes a capability bit or reserved byte; it must
not append fields to this response.

ICD v7 extends the raw-Pod fast frame from 18 to 34 bytes (phase ADC and
pre-update PWM registers). Its interpretation requires the exact v7 handshake;
the element layout is hidden inside the batch's byte vector, so schema hashes
alone cannot catch this change. Phase acquisition uses capability bits 1/2 and
the existing eight reserved bytes; see [the acquisition contract](resistance-bench-plan.md).

ICD v8 keeps the 34-byte decoded frame and bootstrap unchanged, but replaces
concatenated raw frames with independent lossless byte-delta batches. Payloads
are capped at 480 bytes and 24 samples; full-frame fallback handles arbitrary
values without exceeding the MTU. The host rejects malformed batches in full.
This is a semantic wire change, so v7 and v8 hosts/devices must not connect.
See [the encoding contract](telemetry-batch-encoding.md).

ICD v9 keeps the bootstrap and compressed fast-frame encoding unchanged.
`TelemetryConfigAck` now carries the applied decimation and `ControlTiming`
(declared source-clock Hz / programmed ticks per FOC cycle). `actual_fast_hz`
is the integer floor of the derived rate, not a promise of exact whole-Hz timing.
Precision consumers use the ratio, not `HardwareInfo.foc_freq_hz` (requested rate)
or the integer ACK rate. Stop also returns the timing, with decimation zero.
Hosts must not infer decimation by dividing rounded frequencies. Firmware and
host must both be upgraded; v8/v9 connections fail at the frozen bootstrap.

ICD v18 adds the signed fractional `Throttle` control mode and the
`DriveLimits` config group.

ICD v19 puts direction, directional speed ceilings, and both torque tapers
in `Drive`. `Derating` holds temperature and bus voltage ramps. The two
groups use new flash keys and start with defaults until explicitly written.
Re-enter any custom settings for these groups after upgrading. The
bootstrap requires a matching host and device version.

ICD v20 gives `Drive` the direction setting and puts speed and modulation
curves in `Derating` alongside temperature and voltage. Both groups use new
flash keys. Re-enter custom settings for those groups after updating.
Snapshots carry the boot epoch for revisioned apply/persist and can report
resolved values. PWM configuration is staged for the next boot. Hall tuning
is applied on a stopped controller.

ICD v24 types every physical field as a `uom` quantity in SI base units and
drops the unit suffixes (`max_iq_a` → `max_iq`, `resistance_ohm` →
`resistance`). Speeds that were eRPM are electrical rad/s. Values that used a
number to mean "not set" are `Option`s: current limits, the motor's manual
current ceiling, power-loss class and fundamental inductances, the
failsafe brake current, the velocity ramp limit and the derating speed
ceilings and ramps (`null` in `config set`, e.g. `bus_in_max=null` for an
unlimited supply, `accel_limit=null` for no ramp); derating ramps are
`{start, end}` pairs. PI gains are Ω and Ω/s. Motor parameters, current
limits, failsafe, velocity tuning, derating and the installed drive move to
new flash keys: after updating, the device starts those groups from defaults
and the motor must be commissioned again. Settings that a commissioned v23
device kept inside its installed-drive record, such as the Hall calibration
and the feedback mode, start from defaults as well. The pre-geometry Hall
record (key 2) is no longer read. Board calibration and a Hall calibration
saved on its own (key 14) are kept.

v24 also drops the diagnostic raw telemetry encodings. `RawEncoding` has the
single variant `Packed28`, so its postcard index in the raw Arm request and
ACK is 0 instead of 3 and the raw endpoint schema keys change. Blocks keep
their 32-byte header and in-block tag 3; tags 0–2 (Raw34, Packed26,
Packed26Delta) and the full-width fallback flag are rejected, and a frame
Packed28 cannot represent fails the session.

`RawTelemetryRequest::Arm` gains a trailing `max_block_bytes: u16`, the
largest block the requester's link carries in one Ergot frame. The device
fills blocks up to the smaller of that, its own link limit and 2208 bytes,
and rejects values under 60 bytes (a header and one record) as invalid. The
host asks for 478 bytes over BLE (15 records in a 505-byte notification) and
2208 bytes elsewhere. Velocity debug sessions need full blocks.

v24 makes those sessions the only fast telemetry. The `telemetry/fast`
broadcast topic with its byte-delta `FastTelemetryBatch` and the
`cmd/telemetry_config` endpoint are removed; every device serves
`RawTelemetryEndpoint`. The G474 caps its blocks at 997 bytes (34 records)
for its 1024-byte MTU.

The bridge serves `cmd/raw_relay` and `cmd/raw_relay_velocity_debug`, the
controller's two session requests with the same types and replies. A host
behind a bridge sends its requests there. The bridge passes them on from its
own address, so the controller's blocks come to the bridge, and it sends
them to the requester on `telemetry/raw_block` with each Packed28 block of
two or more records rewritten as Delta28 (in-block tag 4, see
`oxifoc_core::raw_delta`). A block that would not shrink, a velocity block
and END pass unchanged, so a stream may mix both layouts and a reader must
take both. The session belongs to the requesting node until its END or
until that node's link goes down, when the bridge stops it. A host whose
link peer is the controller itself still asks the controller.

The bridge serves `cmd/raw_record` where it has memory for recordings:
Status, Start, Stop, Read and Clear of a session it keeps itself
(`oxifoc_core::raw_record`). A recording is the blocks one after another
without an END, and a ring starts at whatever block it still holds. Every
request is idempotent; Start carries the requester's token.

A host that connects while the session is another host's, or the bridge's
recording, is answered `Busy` when it tries to stop the session it found.
It keeps the connection for everything else and refuses its own captures
until that session ends. It used to drop the link and try again.

The bridge adds `cmd/bridge_ota` for application updates over any of its
links.

The bridge carries Ergot over Wi-Fi as COBS frames on one TCP connection,
and `req/bridge_diag` reports that link, with the access point's signal.

The C5 bridge adds `cmd/swd_probe` for time-limited arming and disarming
of wireless SWD over any of its links.
The bridge also publishes text on Ergot's standard formatted-log topic.

From v24 on, the firmware skips flash keys it does not know and keeps them
through compaction. v23 and older fail every read once the map holds a v24
key, so roll back to them only together with their own storage image.

A stored record that fails to read no longer passes for a missing one. The
group runs on defaults, its config snapshot reports `valid: false`, and the
new `ConfigCorrupt` fault category (index 11, Warning) stays raised until
every such group is written again (Apply, Persist, drive setup or reset).
While the current limits, voltage limits or failsafe record is corrupt,
motor starts are rejected.

`ObserverNonFinite` (index 12, Warning) reports that the back-EMF
observer's state went NaN or infinite and the observer restarted. It does
not stop the motor and stays raised until cleared.

v24 adds diagnostics a board without a debug probe can still report.
`req/diag` on the controller answers `Summary` (totals since boot, the
boot epoch and the MCU reset flags), `IsrWindow` (the last one-second
window of control-ISR timing, telemetry and Hall counts, numbered so a
poller sees a missed one) and `Crash` (the last panic or HardFault record,
which survives resets until `ClearCrash`). `req/bridge_diag` is served by
the bridge itself, so it answers even when the controller is silent:
`Links` reports its uptime, reset reason, the SPI, USB, Wi-Fi and
per-link BLE counters and the radio heap, `Crash` and `ClearCrash` its own
panic record.
Every response fits one 505-byte BLE frame.

A command refused for safety now says why: `MotorCommandOutcome::RejectedSafety`
carries a `SafetyReason` (boot or offset calibration running, a stale or
cancelled detection, the Error latch, a stopping fault, a flash or
model-apply operation, invalid board calibration or safety records, no
drive or feedback configuration, a missing Hall reference, braking at
speed without a calibrated current sensor, the failsafe re-arm latch, no
link, an affirmation while stopped, a phase-source change while not idle).
The controller no longer logs these rejections.

`SlowTelemetry` appends the active source's electrical speed, the measured
q current, `stop` and `failsafe`. `stop.cause` says what ended the last run
(commanded, emergency stop, deadman, link loss, the most severe fault, a
step error); `stop.unsolicited` counts runs since boot that ended without
being asked to. `failsafe` is `Idle`, `Stopping` while the stop sequence
carries the motor, or `Latched` until a safe mode acknowledges it.

Faults carry typed values instead of a text string: `FaultInfo.detail` is a
`FaultDetail` (the bus voltage at an over- or under-voltage trip, the
sensor and its reading at an over-temperature, the Hall fault kind,
gate-driver status bits, a failed gate-driver configuration). The device formats no text; clients do (host-lib
`ops::fault::detail_text`). `FaultRequest::History { start }` answers a
page of up to eight `FaultRecord`s: per category since boot, the number of
episodes and the first and last one, each with the registry generation
that raised it and its values. Clearing faults keeps the history.


The host validates, in order:

1. bootstrap magic;
2. exact application protocol version;
3. stable device UUID across reconnects.

A mismatch is terminal and the backend never publishes `connected = true`.
Transient absence/timeouts follow the configured reconnect policy. That policy
also covers failure to become Active, stream registration, and loss of an
established connection; `reconnect = none` therefore means no automatic retry
at any stage.

This small application-level gate is intentionally independent of the larger
ergot-native discovery/introspection design below. It solves semantic skew now,
including changes which remain postcard-compatible, without paying for a new
endpoint or per-socket schema storage.

## 1. The pivotal mechanic: ergot addresses ARE schema-versioned

`endpoint!`/`topic!` compute the wire key as
`Key::for_path::<Payload>(PATH)` (ergot `traits.rs`) — an 8-byte hash of the
path **plus the recursive postcard `Schema` of the payload type**. Therefore:

- Change a field in a request/response/topic type → its `Schema` changes → its
  `Key` changes → it is a **different address on the wire**.
- A host targeting the old key against a device serving the new key gets a
  **routing failure (`NoRoute`), not silent garbage.** Type identity is baked
  into the address — ergot is **fail-closed**, not unversioned.
- Granularity is **per-(endpoint, type) automatically.** Changing `HardwareInfo`
  breaks only that endpoint; `config`/`detect` keep working on their own keys.
- 8-byte hash → collision ≈ 2⁻⁶⁴, treat as exact.
- `FastTelemetryBatch<N>`: the heapless `Vec<_, N>` capacity is **not** in the
  schema, so device `Batch<64>` ↔ host `Batch<256>` stay compatible.

**Correction to the old note:** "postcard has no self-description → mismatch =
silent garbage" is false at the routing layer. The risk is *not* corruption; it
is **a clean failure the host cannot attribute** ("is this a version mismatch or
a transient/absent endpoint?") — and for **topics**, the failure is **silent
absence** (the host's subscription on the old key just never fires; no error).
That silent-topic case is the real reason to gate at connect.

## 2. Three version layers (do not conflate)

| Layer | What | Authority? | Owner |
|---|---|---|---|
| **L1 — ergot wire/proto version** | Header/FrameKind/addressing format | must match first | **ergot** |
| **L2 — schema-key set** | which typed endpoints/topics exist & their shape | mechanical, per-endpoint | ergot (introspection) + the keys themselves |
| **L3 — app semver** | human string for logs/UI | **not** a compat gate | oxifoc |

The keys (L2) are the *real* application-protocol version; L1 is the deeper
gate; L3 is display only.

## 3. L1 — ergot wire version + standard handshake (ergot-side)

Today neither `Header` nor well-known `DeviceInfo` carries a version. If ergot's
own frame format ever changes, peers break with no diagnostic. Proposal:

- Add `ergot_proto_version: u16` to well-known `DeviceInfo`.
- Add a **handshake endpoint** `ErgotDeviceInfoEndpoint: () -> DeviceInfo`
  (point-to-point), alongside the existing broadcast `DeviceInfo` topic (bus
  discovery). Host calls it on connect → identity + `ergot_proto_version`
  (+ optional digest, §4) in one round-trip; confirms alive + compatible.

## 4. L2 — socket-table introspection (ergot-side)

ergot already stores per-socket `(key, nash, frame_kind)` in the router table,
so key-level introspection is "serialize what already exists" — **no new
state.** Cost only appears at the *full-schema* level (a schema pointer per
socket). Forms, cheapest → heaviest:

| Form | Client gets | MCU cost |
|---|---|---|
| **A. `served_digest` (8 B in DeviceInfo)** | commutative fold of all served keys | ~free (incremental on register); fast "identical?" check |
| **B. `SocketQuery` by key** (exists) | present/port for one key | ~free/query; N round-trips for N endpoints |
| **C. enumerate-all** | list of `(key:8, nash:4, kind:1)` ≈13 B/socket | cheap CPU, no new state; ~200 B response → needs pagination/stream for small MTU |
| **D. full DataModel report** (postcard-rpc style) | full recursive schema of every type | heavy: schema pointer per socket (+RAM) + KB on wire → feature-gated, big targets only |

- Global digest equality = "strict identical ICD," **not** "compatible" (host &
  device legitimately serve different key sets — client vs server sockets,
  optional/feature-gated endpoints). So **digest = fast-path only**; on mismatch,
  fall back to per-key probing (B) or enumeration (C) to localize.
- Fold the digest over **app sockets only** (exclude the `ergot/.well-known/*`
  namespace) so it reflects the application surface, not ergot internals.

**Recommended MVP:** A (digest) + B (targeted probe). C is the nice one-shot with
precise "endpoint X changed" diagnostics. D is opt-in.

### 4.1 Why the cost cliff (confirmed runtime fact)

`SocketHeader` (ergot `socket/mod.rs`) holds only `key: Key` (8 B) +
`nash: Option<NameHash>` (4 B) + `frame_kind` — **the schema is NOT retained at
runtime** (it is compile-time, already folded into the Key). So A/B/C
"serialize what's already there" (no new state); **only D** needs new per-socket
storage (a `&'static Schema` pointer) + the schema-descriptor statics in flash
(recursive postcard-schema trees, ~KB for all types). That is the whole reason
D is a different cost class, not a bigger version of C.

### 4.2 The three depths (this is what really separates them)

A Key is a **one-way hash** of `(path ⊕ schema)` — you cannot recover the name
or the shape from it. So introspection comes in three fundamentally different
depths of knowledge:

- **Recognition** — "does this match something I already computed?" (digest, and
  membership of *my own* keys). Cannot interpret anything unknown.
- **Inventory** — "which keys / names exist?" (enumeration): set membership and
  diff at key granularity. An *unrecognized* key is still opaque.
- **Understanding** — "what is the shape, and which field changed?" (DataModel):
  the only depth that makes an *unknown* endpoint intelligible, and the only one
  a generic tool (no ICD source) can consume — like gRPC reflection / OpenAPI.

digest+enumeration live in recognition/inventory (work off keys); DataModel is
the only "understanding" tier — which is exactly why it costs the schema storage.

### 4.3 Enumeration's `(key, nash)` diagnostics — its real value

`nash` carries the (hashed) **name**, `key` carries the (hashed) **shape**. The
pair gives name-level diagnostics without shipping any schema:

| host vs device | verdict |
|---|---|
| same nash, same key | endpoint identical |
| same nash, **different key** | endpoint `X` exists but its **type changed** |
| nash on host, absent on device | endpoint `X` **missing** on device |
| nash on device, absent on host | device serves an endpoint the host doesn't know |

So enumeration localizes to the *named endpoint* and detects shape mismatch —
without full schemas. What it still can't do: explain an endpoint whose **name**
the host doesn't recognize (a truly novel one) — that needs D.

### 4.4 Worked example — device changes `SlowTelemetry.vbus_mv: u32 → u16`

| mechanism | what the host learns |
|---|---|
| `SocketQuery(old key)` | `NoRoute` on the old key — "gone" (not what replaced it) |
| digest | "something differs" (doesn't even know it's SlowTelemetry) |
| enumeration | "`slow_telemetry` exists but its **shape changed** (key ≠ mine)" |
| DataModel | "`SlowTelemetry.vbus_mv`: was `u32`, now `u16`" |

### 4.5 They compose, not compete

```
digest (8 B)   → fast gate: equal ⇒ compatible, stop here
   ↓ differs
enumeration    → localize: which named endpoints diverged in shape
   ↓ need "how" / tooling / codegen
DataModel      → field-level diff, understand the unknown (opt-in)
```
`SocketQuery` is orthogonal: address resolution for a specific key (already used
by `net_stack/discovery.rs::discover_sockets`).

## 5. Schema evolve — opt-in append-tolerant keys (ergot-side, ambitious)

Strict schema-keying gives fail-closed but **no backward-evolvability** (adding a
field = new address). Idea: a per-type opt-in

```rust
#[derive(Schema)] #[schema(evolve)]
struct SlowTelemetry { /* stable prefix */, /* append-only optional tail */ }
```

A type marked `evolve` hashes only its **stable prefix** into the Key; appending
trailing optional fields does **not** change the Key → an old client still
routes and decodes the prefix, new fields read as default.

- Gives true append-compatibility for chosen slow-moving descriptors
  (DeviceInfo, SlowTelemetry, AppInfo) while keeping strict fail-closed
  everywhere else.
- **Trade-off:** for `evolve` types you lose automatic fail-closed on tail-shape
  drift (caught only by append-only discipline). So **opt-in, never default**;
  bad for Pod frames, good for descriptors. Separate large RFC against ergot /
  postcard-schema. **Don't forget — architecturally the nicest of the lot.**

## 6. oxifoc-side: split the custom device-info

The current `HardwareInfo` conflates two concerns; split them:

- **Identity** (name / uuid / mcu / description) → **ergot well-known
  `DeviceInfo`** (it duplicates ergot's job). Drop from oxifoc.
- **Motor descriptor** (foc_freq_hz, max_current_a, **`BoardCalib`** — see
  [telemetry-enrichment.md](telemetry-enrichment.md), app semver L3) → keep a
  lean oxifoc `AppInfoEndpoint`. Candidate for `#[schema(evolve)]` once §5 exists
  so the descriptor can grow without a hard break.
- `set_link_active` (today fired by the HardwareInfo request) → move to ergot
  interface-Active (`state_monitor` already watches `STATE_NOTIFY`).

Host at-connect order: L1 check (ergot_proto_version) → L2 (needed keys present
via digest/probe) → read AppInfo → build `EnrichCtx`. L1/L2 mismatch → friendly
error **before** relying on silent topic data.

## 7. Bidirectional compatibility — stance

Asymmetric. oxifoc is a monorepo (device+host built together) so same-release
skew is rare; full N×M compat is overkill. What's worth it, in order:

1. **Clean mismatch detection** (friendly "firmware too old/new") instead of
   silent failure — cheap, high value (L1 + digest).
2. **Graceful degradation** (bind matching endpoints, disable the rest) — medium
   value, moderate cost (L2 enumeration).
3. **Full multi-version coexistence** (serve V1+V2 in parallel, host negotiates)
   — only per-endpoint, temporarily, when a fleet can't update atomically.

Backward compat (new host ↔ old device) matters more than forward (the host app
updates more often than field firmware).

## 8. Work split

**ergot (upstream):** `ergot_proto_version` in `DeviceInfo`; `DeviceInfo`
handshake endpoint; `served_digest` + `SocketQuery` enumerate-all; later
`#[schema(evolve)]` (own RFC). *(Maintained by us — feasible to land.)*

**oxifoc:** migrate identity → ergot `DeviceInfo`; lean `AppInfoEndpoint`
(foc/current/**BoardCalib**/semver); host connect-time L1/L2 checks; drop the
HardwareInfo handshake role.

## 9. Roadmap / order (agreed)

Build enrichment first (the real goal, pure-core, CI-testable, no hardware);
defer the heavy versioning/ergot work until "host updates separately from
firmware" actually bites — but slot the tiny L1 in before any release.

- **Phase 0** — ✅ DONE (`5d9bb17`) — design notes committed.
- **Phase 1** — ✅ DONE (`8ee6f84`) — core `Scale` codec + `enrich`/`RichSample`/
  `EnrichCtx` + `BoardCalib` (bridge, not sub-struct — see 1c) +
  `ShuntCurrentSense::from_calib` + 6 tests. See
  [telemetry-enrichment.md](telemetry-enrichment.md).
- **Phase 2** — ✅ DONE (`3ef160a`) — `BoardCalib` field on `HardwareInfo` (3
  boards); host builds `EnrichCtx` at connect (calib + DcOffsets + MotorParams,
  graceful fallback); `enrich` in `record` (parquet amps/id/iq/… columns) +
  `watch`. GUI enrichment — ✅ DONE (`8436a01`).
- **Phase 3** — ✅ DONE (`cde3a80`, oxifoc side) — `sw` via
  `env!("CARGO_PKG_VERSION")`; `ICD_PROTO_VERSION` + `HardwareInfo.proto_version`
  + host connect-time mismatch warning. **1c** (BoardCalib as a genuine
  sub-struct) — ✅ DONE (`4f00909`). **Remaining:** the ergot-wire
  `ergot_proto_version` in ergot's `DeviceInfo` (ergot repo, L1 §3). Known
  limitation (review 2026-07-06): the mismatch warning only fires for
  semantics-only changes with identical shapes — a shape change to
  `HardwareInfo` itself changes the response schema key, ergot refuses
  delivery, and the user sees a handshake timeout with no version
  diagnostics instead of the friendly warning.
- **Phase 4** — heavy pass, only under real coexistence pressure: ergot
  `served_digest` + `SocketQuery` enumerate-all (L2); oxifoc device-info split
  (§6: identity → ergot `DeviceInfo`, motor descriptor → lean `AppInfoEndpoint`,
  drop the HardwareInfo handshake role); `#[schema(evolve)]` RFC (§5).

**Near-term fork — how `BoardCalib` reaches the host (Phase 2 vs Phase 4):**
§6 describes the clean end-state (`BoardCalib` in a lean `AppInfoEndpoint`, after
the device-info split). But the *agreed near-term* is to add `BoardCalib` as a
**field on the existing `HardwareInfo`** — a breaking wire change, which is free
on this solo experimental branch (everything rebuilds together). "Breaking the
wire twice" (now to add the field, later to restructure into `AppInfo`) costs
nothing here, and it avoids blocking the enrichment feature on the full
device-info refactor. Phase 4 absorbs the field into the clean `AppInfo`.
