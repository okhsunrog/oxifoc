//! Controller diagnostics (`req/diag`): what an assembled board, without a
//! debug probe, can still tell about its own health.
//!
//! The ISR keeps counting as before; a once-per-second task folds the counts
//! into an [`IsrWindow`] and the running totals of a [`DiagSummary`]. Reading
//! is idempotent, so several clients can poll without disturbing each other;
//! `window` tells a poller whether it missed one.

use heapless::String;

pub use crate::foc::phase::StartupPhase;
use postcard_schema::Schema;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DiagRequest {
    /// Totals since boot and the reset cause.
    Summary,
    /// The last completed one-second window.
    IsrWindow,
    /// The last panic or HardFault record, kept across resets until cleared.
    Crash,
    /// Forget the crash record (answers `Crash(None)`).
    ClearCrash,
    /// Sensorless start counters and the trace of the last start.
    Startup,
}

// postcard encodes the variant index — append only. A response lives only
// while the server encodes it, so the trace's size is no burden.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DiagResponse {
    Summary(DiagSummary),
    IsrWindow(IsrWindow),
    /// No completed window yet, or this firmware does not measure it.
    Unavailable,
    Crash(Option<CrashRecord>),
    Startup(StartupDiag),
}

/// Events a [`StartupTrace`] keeps: the latest ones, older ones are counted
/// in `dropped`.
pub const STARTUP_TRACE_EVENTS: usize = 12;

/// What the sensorless start sequencer did: counters since boot and the
/// trace of the last start. It replaces the sequencer's log lines, which an
/// assembled board has no probe to read.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StartupDiag {
    pub counters: StartupCounters,
    pub last: Option<StartupTrace>,
}

/// Counters since boot; they only grow, and wrap.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StartupCounters {
    /// Sensorless starts begun (each opens with the deadshort probe).
    pub starts: u32,
    /// Drive engaged while the observer already tracked, so no start ran.
    pub skipped: u32,
    /// Deadshort probes that caught a spinning rotor and handed off at once.
    pub caught_spinning: u32,
    /// Handoff-confirm probes, and how they ended.
    pub probes: u32,
    pub confirmed: u32,
    pub unconfirmed: u32,
    /// Probes that measured a spinning rotor the observer did not track:
    /// the observer was seeded from the probe.
    pub seeded: u32,
    /// Holds that gave up without a confirmed handoff and started over.
    pub recycles: u32,
}

/// The last sensorless start.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StartupTrace {
    /// `counters.starts` when it began, so a poller can tell starts apart.
    pub start: u32,
    /// Commanded direction, +1 or −1.
    pub direction: i8,
    /// Open-loop angle it began from, electrical radians.
    pub angle0: f32,
    /// Where the sequencer is now; `Inactive` once it handed off or the
    /// drive ended.
    pub phase: StartupPhase,
    /// The latest events, oldest first.
    pub events: heapless::Vec<StartupEvent, STARTUP_TRACE_EVENTS>,
    /// Older events that no longer fit.
    pub dropped: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct StartupEvent {
    /// Time since the start began, ms.
    pub t_ms: u32,
    pub kind: StartupEventKind,
}

/// Velocities are electrical rad/s, angles electrical radians.
// postcard encodes the variant index — append only.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StartupEventKind {
    /// The sequencer moved between phases. `velocity` is the open-loop
    /// velocity and `current` the measured |i|, A.
    Phase {
        from: StartupPhase,
        to: StartupPhase,
        velocity: f32,
        observer_velocity: f32,
        current: f32,
    },
    /// The deadshort probe caught a spinning rotor; the observer was seeded
    /// from it.
    CaughtSpinning { angle: f32, velocity: f32 },
    /// A handoff-confirm probe ended: what the short-circuit current
    /// measured against what the observer claimed. `emf` is the averaged
    /// α/β back-EMF, V.
    Probe {
        result: ProbeResult,
        velocity: f32,
        angle: f32,
        claim_velocity: f32,
        claim_angle: f32,
        emf: [f32; 2],
    },
    /// The hold gave up; the observer was reset and the start begins again.
    Recycled,
    /// Still holding for the observer, sampled about every half second.
    Holding {
        velocity: f32,
        observer_velocity: f32,
        observer_ready: bool,
        confidence: f32,
    },
}

// postcard encodes the variant index — append only.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ProbeResult {
    /// The probe corroborated the observer: closed loop engaged.
    Confirmed,
    /// It did not; back to the hold for a retry.
    Unconfirmed,
    /// It measured a spinning rotor the observer did not track: the
    /// observer was seeded from the probe and closed loop engaged.
    Seeded,
}

pub const CRASH_FILE_LEN: usize = 48;
pub const CRASH_MESSAGE_LEN: usize = 96;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CrashKind {
    Panic,
    HardFault,
}

/// What the firmware recorded when it last panicked or hard-faulted. It
/// lives in RAM that survives a reset (not a power cycle) and stays until a
/// client clears it, so a crash followed by more reboots is not lost.
///
/// The bridge records panics only: its CPU exceptions arrive as panics
/// whose message names the cause and the faulting address.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CrashRecord {
    pub kind: CrashKind,
    /// Boots since the crash (1 = the reboot right after it).
    pub boots_since: u16,
    /// Time since boot when it happened.
    pub uptime_ms: u32,
    /// Faulting PC and LR for a HardFault; 0 for a panic.
    pub pc: u32,
    pub lr: u32,
    /// Configurable and HardFault status registers (CFSR, HFSR).
    pub cfsr: u32,
    pub hfsr: u32,
    /// Panic location and message, truncated to fit.
    pub file: String<CRASH_FILE_LEN>,
    pub line: u32,
    pub message: String<CRASH_MESSAGE_LEN>,
}

/// Why the controller last came out of reset (the MCU's reset flags, read
/// once at boot and then cleared). Several can be set at once: a power-on
/// reset also reports `pin` and `brown_out` on the STM32F4.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ResetFlags {
    pub power_on: bool,
    pub brown_out: bool,
    pub pin: bool,
    pub software: bool,
    pub independent_watchdog: bool,
    pub window_watchdog: bool,
    pub low_power: bool,
}

/// Totals since boot. Counters only grow, so a client compares two reads
/// (a bench run checks before/after) and a lost read costs nothing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct DiagSummary {
    /// Changes on every boot; a different value means the counters restarted.
    pub boot_epoch: u64,
    pub uptime_ms: u64,
    pub reset: ResetFlags,
    /// One-second windows completed since boot.
    pub windows: u32,
    /// Control ISRs longer than one PWM period.
    pub isr_overruns: u32,
    /// Longest control ISR body seen, CPU cycles.
    pub isr_max_cycles: u32,
    /// Entry-to-entry intervals well beyond / short of one period.
    pub isr_long_intervals: u32,
    pub isr_short_intervals: u32,
    /// Fast-telemetry samples queued and dropped by the producer.
    pub telemetry_pushed: u32,
    pub telemetry_dropped: u32,
    /// Hall edges and capture overruns; edges serve as an odometer source.
    pub hall_edges: u32,
    pub hall_overcaptures: u32,
}

/// One second of control-ISR timing.
/// Cycle counts are DWT CPU cycles; averages are `cycles / samples`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct IsrWindow {
    /// Sequence number of this window (1 = the first after boot).
    pub window: u32,
    /// CPU cycles the window spanned; 0 when the cycle counter restarted
    /// inside it (a debugger attach), so loads are not computable.
    pub elapsed_cycles: u32,
    /// Cycles of one PWM period, the ISR budget.
    pub budget_cycles: u32,
    pub isr: CycleStats,
    /// Only ISRs in active current/velocity control with a nonzero speed.
    pub motion: CycleStats,
    pub overruns: u32,
    pub intervals: IntervalStats,
    pub telemetry: TelemetryStats,
    pub hall: HallStats,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CycleStats {
    pub samples: u32,
    pub sum_cycles: u32,
    pub max_cycles: u32,
}

/// ISR entry-to-entry intervals (CPU cycles).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct IntervalStats {
    pub samples: u32,
    pub sum_cycles: u32,
    pub min_cycles: u32,
    pub max_cycles: u32,
    pub long: u32,
    pub short: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TelemetryStats {
    pub pushed: u32,
    pub dropped: u32,
    pub read: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HallStats {
    /// Raw sensor pins (bits 0..=2) at the end of the window.
    pub state: u8,
    pub edges: u32,
    pub overcaptures: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BridgeDiagRequest {
    /// Uptime, reset reason and the counters of every link.
    Links,
    /// The bridge's last panic record, kept across resets until cleared.
    Crash,
    /// Forget the crash record (answers `Crash(None)`).
    ClearCrash,
}

// postcard encodes the variant index — append only.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BridgeDiagResponse {
    Links(BridgeDiag),
    Crash(Option<CrashRecord>),
}

/// Bridge diagnostics (`req/bridge_diag`, served by the bridge itself): the
/// links it carries, reachable over BLE even when the controller is silent.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BridgeDiag {
    pub uptime_ms: u64,
    /// The bridge MCU's raw reset-reason code (ESP32-C5 `SocResetReason`;
    /// 0 = unknown, 0x01 power-on, 0x03 software, 0x0F brown-out). A panic
    /// and an update both end in a software reset.
    pub reset_reason: u8,
    pub spi: SpiLinkDiag,
    pub usb: UsbLinkDiag,
    pub ble: [BleLinkDiag; BRIDGE_BLE_LINKS],
    pub wifi: WifiLinkDiag,
    pub heap: HeapDiag,
    pub relay: RelayDiag,
    pub sched: SchedDiag,
}

/// How promptly the bridge's thread executor runs its tasks, and what the
/// wireless SWD probe costs it. Maxima are since boot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SchedDiag {
    /// Longest a top-priority task woke after its 10 ms timer was due, µs.
    pub max_late_us: u32,
    /// Its wake-ups more than 20, 100 and 500 ms late.
    pub late_over_20ms: u32,
    pub late_over_100ms: u32,
    pub late_over_500ms: u32,
    /// CMSIS-DAP commands the probe ran, and the time they took in total.
    pub dap_commands: u32,
    pub dap_busy_us: u32,
    /// The longest one, µs, and its command id.
    pub dap_max_us: u32,
    pub dap_max_command: u8,
}

pub const BRIDGE_BLE_LINKS: usize = 2;

/// The bridge's relay of fast telemetry sessions. Counters only grow, and
/// wrap.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RelayDiag {
    /// Envelopes sent on to a host.
    pub envelopes: u32,
    /// Their bytes as the controller sent them.
    pub bytes_in: u32,
    /// Their bytes as they left, most blocks rewritten as Delta28.
    pub bytes_out: u32,
    /// Blocks missing from a session's sequence when the next one arrived:
    /// lost in a damaged SPI slot, or refused by the relay's full queue.
    pub missed: u32,
    /// Envelopes the bridge lost: malformed, or refused by the host's link.
    pub dropped: u32,
    /// Microseconds spent rewriting envelopes and queueing them.
    pub busy_us: u32,
}

/// The bridge's radio heap, which the Wi-Fi and BLE drivers share. Bytes;
/// all zero in an image without a radio.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HeapDiag {
    pub size: u32,
    pub free: u32,
    /// Least free space since boot.
    pub lowest_free: u32,
}

/// SPI link to the controller. Counters only grow.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SpiLinkDiag {
    pub slots: u32,
    pub errors: u32,
    pub length_errors: u32,
    pub crc_errors: u32,
    pub header_errors: u32,
    /// Controller boots the bridge has seen (its link epoch changed),
    /// including the first one after the bridge started.
    pub peer_boots: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct UsbLinkDiag {
    /// Frames the outbound queue had no room for.
    pub dropped: u32,
    pub write_errors: u32,
    /// Largest single write grant, bytes.
    pub max_grant: u32,
}

/// Ergot TCP link over Wi-Fi; all zero in an image without it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct WifiLinkDiag {
    pub connected: bool,
    pub connects: u32,
    /// Frames the outbound queue had no room for.
    pub dropped: u32,
    /// Most bytes the TCP transmit buffer has held.
    pub max_backlog: u32,
    /// The access point's signal as the bridge receives it, dBm, read once
    /// a second; `None` while not associated.
    pub signal_dbm: Option<i8>,
}

/// One BLE central slot. Counters only grow.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, Schema)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BleLinkDiag {
    pub connected: bool,
    /// Encrypted with a stored bond.
    pub trusted: bool,
    pub connects: u32,
    pub disconnects: u32,
    /// HCI reason of the last disconnect (0 = none yet).
    pub last_disconnect_reason: u8,
    /// Links dropped for neither bonding nor pairing in time.
    pub untrusted_drops: u32,
    pub notify_errors: u32,
    /// Frames the link's outbound queue had no room for.
    pub dropped: u32,
}

impl CycleStats {
    pub fn average(&self) -> Option<u32> {
        self.sum_cycles.checked_div(self.samples)
    }
}

impl IntervalStats {
    pub fn average(&self) -> Option<u32> {
        self.sum_cycles.checked_div(self.samples)
    }
}

impl IsrWindow {
    /// Share of the window spent in the ISR, percent.
    pub fn load_percent(&self) -> Option<u32> {
        let elapsed = u64::from(self.elapsed_cycles);
        (elapsed != 0).then(|| (u64::from(self.isr.sum_cycles) * 100 / elapsed) as u32)
    }
}

impl DiagSummary {
    /// Fold one completed window into the totals.
    pub fn absorb(&mut self, window: &IsrWindow) {
        self.windows = self.windows.wrapping_add(1);
        self.isr_overruns = self.isr_overruns.wrapping_add(window.overruns);
        self.isr_max_cycles = self.isr_max_cycles.max(window.isr.max_cycles);
        self.isr_long_intervals = self.isr_long_intervals.wrapping_add(window.intervals.long);
        self.isr_short_intervals = self
            .isr_short_intervals
            .wrapping_add(window.intervals.short);
        self.telemetry_pushed = self.telemetry_pushed.wrapping_add(window.telemetry.pushed);
        self.telemetry_dropped = self
            .telemetry_dropped
            .wrapping_add(window.telemetry.dropped);
        self.hall_edges = self.hall_edges.wrapping_add(window.hall.edges);
        self.hall_overcaptures = self
            .hall_overcaptures
            .wrapping_add(window.hall.overcaptures);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every response must fit one BLE notification (505 bytes, of which
    /// the Ergot header takes up to 24).
    #[test]
    fn largest_responses_fit_a_ble_frame() {
        let stats = CycleStats {
            samples: u32::MAX,
            sum_cycles: u32::MAX,
            max_cycles: u32::MAX,
        };
        let window = IsrWindow {
            window: u32::MAX,
            elapsed_cycles: u32::MAX,
            budget_cycles: u32::MAX,
            isr: stats,
            motion: stats,
            overruns: u32::MAX,
            intervals: IntervalStats {
                samples: u32::MAX,
                sum_cycles: u32::MAX,
                min_cycles: u32::MAX,
                max_cycles: u32::MAX,
                long: u32::MAX,
                short: u32::MAX,
            },
            telemetry: TelemetryStats {
                pushed: u32::MAX,
                dropped: u32::MAX,
                read: u32::MAX,
            },
            hall: HallStats {
                state: u8::MAX,
                edges: u32::MAX,
                overcaptures: u32::MAX,
            },
        };
        let summary = DiagSummary {
            boot_epoch: u64::MAX,
            uptime_ms: u64::MAX,
            reset: ResetFlags {
                power_on: true,
                brown_out: true,
                pin: true,
                software: true,
                independent_watchdog: true,
                window_watchdog: true,
                low_power: true,
            },
            windows: u32::MAX,
            isr_overruns: u32::MAX,
            isr_max_cycles: u32::MAX,
            isr_long_intervals: u32::MAX,
            isr_short_intervals: u32::MAX,
            telemetry_pushed: u32::MAX,
            telemetry_dropped: u32::MAX,
            hall_edges: u32::MAX,
            hall_overcaptures: u32::MAX,
        };
        // Worst case for the strings: every character takes two UTF-8 bytes.
        let mut message = String::<CRASH_MESSAGE_LEN>::new();
        while message.push('\u{7ff}').is_ok() {}
        let mut file = String::<CRASH_FILE_LEN>::new();
        while file.push('\u{7ff}').is_ok() {}
        let crash = CrashRecord {
            kind: CrashKind::HardFault,
            boots_since: u16::MAX,
            uptime_ms: u32::MAX,
            pc: u32::MAX,
            lr: u32::MAX,
            cfsr: u32::MAX,
            hfsr: u32::MAX,
            file,
            line: u32::MAX,
            message,
        };
        let link = BleLinkDiag {
            connected: true,
            trusted: true,
            connects: u32::MAX,
            disconnects: u32::MAX,
            last_disconnect_reason: u8::MAX,
            untrusted_drops: u32::MAX,
            notify_errors: u32::MAX,
            dropped: u32::MAX,
        };
        let bridge = BridgeDiag {
            uptime_ms: u64::MAX,
            reset_reason: u8::MAX,
            spi: SpiLinkDiag {
                slots: u32::MAX,
                errors: u32::MAX,
                length_errors: u32::MAX,
                crc_errors: u32::MAX,
                header_errors: u32::MAX,
                peer_boots: u32::MAX,
            },
            usb: UsbLinkDiag {
                dropped: u32::MAX,
                write_errors: u32::MAX,
                max_grant: u32::MAX,
            },
            ble: [link; BRIDGE_BLE_LINKS],
            wifi: WifiLinkDiag {
                connected: true,
                connects: u32::MAX,
                dropped: u32::MAX,
                max_backlog: u32::MAX,
                signal_dbm: Some(i8::MIN),
            },
            heap: HeapDiag {
                size: u32::MAX,
                free: u32::MAX,
                lowest_free: u32::MAX,
            },
            relay: RelayDiag {
                envelopes: u32::MAX,
                bytes_in: u32::MAX,
                bytes_out: u32::MAX,
                missed: u32::MAX,
                dropped: u32::MAX,
                busy_us: u32::MAX,
            },
            sched: SchedDiag {
                max_late_us: u32::MAX,
                late_over_20ms: u32::MAX,
                late_over_100ms: u32::MAX,
                late_over_500ms: u32::MAX,
                dap_commands: u32::MAX,
                dap_busy_us: u32::MAX,
                dap_max_us: u32::MAX,
                dap_max_command: u8::MAX,
            },
        };
        let mut buf = [0u8; 512];
        for response in [
            BridgeDiagResponse::Links(bridge),
            BridgeDiagResponse::Crash(Some(crash.clone())),
        ] {
            let len = postcard::to_slice(&response, &mut buf).unwrap().len();
            assert!(len + 24 <= 505, "{response:?}: {len} bytes");
        }
        for response in [
            DiagResponse::IsrWindow(window),
            DiagResponse::Summary(summary),
            DiagResponse::Crash(Some(crash)),
            DiagResponse::Startup(largest_startup()),
        ] {
            let len = postcard::to_slice(&response, &mut buf).unwrap().len();
            assert!(len + 24 <= 505, "{response:?}: {len} bytes");
        }
    }

    fn largest_startup() -> StartupDiag {
        let probe = StartupEvent {
            t_ms: u32::MAX,
            kind: StartupEventKind::Probe {
                result: ProbeResult::Seeded,
                velocity: f32::MAX,
                angle: f32::MAX,
                claim_velocity: f32::MAX,
                claim_angle: f32::MAX,
                emf: [f32::MAX; 2],
            },
        };
        StartupDiag {
            counters: StartupCounters {
                starts: u32::MAX,
                skipped: u32::MAX,
                caught_spinning: u32::MAX,
                probes: u32::MAX,
                confirmed: u32::MAX,
                unconfirmed: u32::MAX,
                seeded: u32::MAX,
                recycles: u32::MAX,
            },
            last: Some(StartupTrace {
                start: u32::MAX,
                direction: -1,
                angle0: f32::MAX,
                phase: StartupPhase::Recover,
                events: core::iter::repeat_n(probe, STARTUP_TRACE_EVENTS).collect(),
                dropped: u16::MAX,
            }),
        }
    }

    #[test]
    fn summary_accumulates_windows() {
        let mut summary = DiagSummary::default();
        let window = IsrWindow {
            overruns: 2,
            isr: CycleStats {
                max_cycles: 7_000,
                ..Default::default()
            },
            hall: HallStats {
                edges: 430,
                ..Default::default()
            },
            ..Default::default()
        };
        summary.absorb(&window);
        summary.absorb(&IsrWindow {
            isr: CycleStats {
                max_cycles: 6_000,
                ..Default::default()
            },
            ..window
        });
        assert_eq!(summary.windows, 2);
        assert_eq!(summary.isr_overruns, 4);
        assert_eq!(summary.isr_max_cycles, 7_000);
        assert_eq!(summary.hall_edges, 860);
    }
}
