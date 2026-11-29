//! `diag` subcommand: controller diagnostics over `req/diag` (ISR timing,
//! totals since boot, reset cause) — what an assembled board can report
//! without a debug probe.

use std::time::{Duration, Instant};

use anyhow::Result;
use clap::Subcommand;
use oxifoc_core::types::diag::{
    BridgeDiag, CrashRecord, DiagSummary, IsrWindow, ProbeResult, StartupDiag, StartupEventKind,
};
use oxifoc_host_lib::{HostRuntime, ops::diag as ops};

use crate::emit;

#[derive(Subcommand)]
pub enum DiagAction {
    /// Totals since boot and the reset cause
    Summary,
    /// The last completed one-second ISR window
    Isr {
        /// Keep printing each new window for this many seconds
        #[arg(long, default_value_t = 0)]
        watch: u64,
    },
    /// The bridge's own link counters and crash record; works without the controller
    Bridge {
        /// Forget the bridge's crash record after printing it
        #[arg(long)]
        clear_crash: bool,
    },
    /// Sensorless start counters and the trace of the last start
    Startup,
    /// Time round trips to the controller and to the bridge in turn; print the slow ones
    Latency {
        /// How long to measure
        #[arg(long, default_value_t = 30)]
        seconds: u64,
        /// Round trips slower than this are printed, ms
        #[arg(long, default_value_t = 50)]
        slow_ms: u64,
    },
    /// The last panic/HardFault record (kept across resets until cleared)
    Crash {
        /// Forget the record after printing it
        #[arg(long)]
        clear: bool,
    },
}

pub fn run(runtime: &HostRuntime, action: DiagAction, json: bool) -> Result<()> {
    match action {
        DiagAction::Summary => {
            let summary = ops::summary(&runtime.cmd_tx)?;
            emit(
                json,
                serde_json::to_value(summary)?,
                format_summary(&summary),
            );
        }
        DiagAction::Bridge { clear_crash } => {
            let bridge = ops::bridge(&runtime.cmd_tx)?;
            let crash = ops::bridge_crash(&runtime.cmd_tx)?;
            let mut value = serde_json::to_value(bridge)?;
            value["crash"] = serde_json::to_value(&crash)?;
            let human = format!(
                "{}\ncrash: {}",
                format_bridge(&bridge),
                crash
                    .as_ref()
                    .map_or_else(|| "none".to_string(), format_bridge_crash)
            );
            emit(json, value, human);
            if clear_crash && crash.is_some() {
                ops::clear_bridge_crash(&runtime.cmd_tx)?;
            }
        }
        DiagAction::Latency { seconds, slow_ms } => {
            let start = Instant::now();
            let deadline = start + Duration::from_secs(seconds);
            let slow = Duration::from_millis(slow_ms);
            let mut worst = [Duration::ZERO; 2];
            let mut count = [0u32; 2];
            while Instant::now() < deadline {
                for (side, name) in ["controller", "bridge"].into_iter().enumerate() {
                    let sent = Instant::now();
                    let result = if side == 0 {
                        ops::summary(&runtime.cmd_tx).map(|_| ())
                    } else {
                        ops::bridge(&runtime.cmd_tx).map(|_| ())
                    };
                    let took = sent.elapsed();
                    count[side] += 1;
                    worst[side] = worst[side].max(took);
                    if took > slow || result.is_err() {
                        println!(
                            "{:8.3}s {name:10} {:7.1} ms{}",
                            (sent - start).as_secs_f64(),
                            took.as_secs_f64() * 1e3,
                            result.err().map_or_else(String::new, |e| format!(" {e:#}"))
                        );
                    }
                }
                std::thread::sleep(Duration::from_millis(10));
            }
            println!(
                "controller: {} round trips, worst {:.1} ms; bridge: {}, worst {:.1} ms",
                count[0],
                worst[0].as_secs_f64() * 1e3,
                count[1],
                worst[1].as_secs_f64() * 1e3
            );
        }
        DiagAction::Startup => {
            let startup = ops::startup(&runtime.cmd_tx)?;
            emit(
                json,
                serde_json::to_value(&startup)?,
                format_startup(&startup),
            );
        }
        DiagAction::Crash { clear } => {
            let record = ops::crash(&runtime.cmd_tx)?;
            let human = record
                .as_ref()
                .map_or_else(|| "no crash recorded".to_string(), format_crash);
            emit(json, serde_json::to_value(&record)?, human);
            if clear && record.is_some() {
                ops::clear_crash(&runtime.cmd_tx)?;
            }
        }
        DiagAction::Isr { watch } => {
            let deadline = Instant::now() + Duration::from_secs(watch);
            let mut last = None;
            loop {
                match ops::isr_window(&runtime.cmd_tx)? {
                    Some(window) if last != Some(window.window) => {
                        last = Some(window.window);
                        emit(json, serde_json::to_value(window)?, format_window(&window));
                    }
                    Some(_) => {}
                    None if watch == 0 => {
                        emit(json, serde_json::Value::Null, "no ISR window yet".into());
                    }
                    None => {}
                }
                if Instant::now() >= deadline {
                    break;
                }
                std::thread::sleep(Duration::from_millis(400));
            }
        }
    }
    Ok(())
}

fn format_summary(s: &DiagSummary) -> String {
    let r = &s.reset;
    let reset: Vec<&str> = [
        (r.power_on, "power-on"),
        (r.brown_out, "brown-out"),
        (r.pin, "pin"),
        (r.software, "software"),
        (r.independent_watchdog, "IWDG"),
        (r.window_watchdog, "WWDG"),
        (r.low_power, "low-power"),
    ]
    .into_iter()
    .filter_map(|(set, name)| set.then_some(name))
    .collect();
    format!(
        "boot_epoch={:#x} uptime={:.1}s reset=[{}]\n\
         windows={} isr: overruns={} max={} long_intervals={} short_intervals={}\n\
         telemetry: pushed={} dropped={}  hall: edges={} overcaptures={}",
        s.boot_epoch,
        s.uptime_ms as f64 / 1000.0,
        reset.join(","),
        s.windows,
        s.isr_overruns,
        s.isr_max_cycles,
        s.isr_long_intervals,
        s.isr_short_intervals,
        s.telemetry_pushed,
        s.telemetry_dropped,
        s.hall_edges,
        s.hall_overcaptures,
    )
}

fn format_startup(s: &StartupDiag) -> String {
    let c = &s.counters;
    let mut out = format!(
        "starts={} skipped={} caught_spinning={} probes={} (confirmed={} unconfirmed={} \
         seeded={}) recycles={}",
        c.starts,
        c.skipped,
        c.caught_spinning,
        c.probes,
        c.confirmed,
        c.unconfirmed,
        c.seeded,
        c.recycles,
    );
    let Some(t) = &s.last else {
        out.push_str("\nno start yet");
        return out;
    };
    out.push_str(&format!(
        "\nstart #{} dir={:+} angle0={:.3} now={:?}{}",
        t.start,
        t.direction,
        t.angle0,
        t.phase,
        if t.dropped > 0 {
            format!(" ({} earlier events dropped)", t.dropped)
        } else {
            String::new()
        },
    ));
    for e in &t.events {
        let line = match e.kind {
            StartupEventKind::Phase {
                from,
                to,
                velocity,
                observer_velocity,
                current,
            } => format!(
                "{from:?} -> {to:?} vel={velocity:.1} observer_vel={observer_velocity:.1} \
                 |i|={current:.2} A"
            ),
            StartupEventKind::CaughtSpinning { angle, velocity } => {
                format!("caught spinning rotor angle={angle:.3} vel={velocity:.1}")
            }
            StartupEventKind::Probe {
                result,
                velocity,
                angle,
                claim_velocity,
                claim_angle,
                emf,
            } => format!(
                "probe {}: vel={velocity:.1} angle={angle:.3} vs observer vel={claim_velocity:.1} \
                 angle={claim_angle:.3} emf=({:.3}, {:.3}) V",
                match result {
                    ProbeResult::Confirmed => "confirmed",
                    ProbeResult::Unconfirmed => "unconfirmed",
                    ProbeResult::Seeded => "seeded the observer",
                },
                emf[0],
                emf[1],
            ),
            StartupEventKind::Recycled => "hold gave up: observer reset, start again".into(),
            StartupEventKind::Holding {
                velocity,
                observer_velocity,
                observer_ready,
                confidence,
            } => format!(
                "holding vel={velocity:.1} observer_vel={observer_velocity:.1} \
                 ready={observer_ready} confidence={confidence:.2}"
            ),
        };
        out.push_str(&format!("\n  {:>7.3}s {line}", f64::from(e.t_ms) / 1000.0));
    }
    out
}

fn format_bridge(b: &BridgeDiag) -> String {
    let mut out = format!(
        "bridge uptime={:.1}s reset_reason={:#04x}\n\
         spi: slots={} errors={} (length={} crc={} header={}) controller_boots={}\n\
         usb: dropped={} write_errors={} max_grant={}",
        b.uptime_ms as f64 / 1000.0,
        b.reset_reason,
        b.spi.slots,
        b.spi.errors,
        b.spi.length_errors,
        b.spi.crc_errors,
        b.spi.header_errors,
        b.spi.peer_boots,
        b.usb.dropped,
        b.usb.write_errors,
        b.usb.max_grant,
    );
    for (link, l) in b.ble.iter().enumerate() {
        out.push_str(&format!(
            "\nble{link}: {} connects={} disconnects={} last_reason={:#04x} \
             untrusted_drops={} notify_errors={} dropped={}",
            match (l.connected, l.trusted) {
                (false, _) => "free",
                (true, false) => "connected",
                (true, true) => "trusted",
            },
            l.connects,
            l.disconnects,
            l.last_disconnect_reason,
            l.untrusted_drops,
            l.notify_errors,
            l.dropped,
        ));
    }
    out.push_str(&format!(
        "\nwifi: {} connects={} dropped={} max_backlog={} signal={}",
        if b.wifi.connected {
            "connected"
        } else {
            "free"
        },
        b.wifi.connects,
        b.wifi.dropped,
        b.wifi.max_backlog,
        b.wifi
            .signal_dbm
            .map_or_else(|| "none".into(), |dbm| format!("{dbm} dBm")),
    ));
    out.push_str(&format!(
        "\nheap: free={} lowest={} of {}",
        b.heap.free, b.heap.lowest_free, b.heap.size,
    ));
    out.push_str(&format!(
        "\nrelay: envelopes={} bytes_in={} bytes_out={} missed={} dropped={} busy_us={}",
        b.relay.envelopes,
        b.relay.bytes_in,
        b.relay.bytes_out,
        b.relay.missed,
        b.relay.dropped,
        b.relay.busy_us,
    ));
    out.push_str(&format!(
        "\nsched: max_late={}us late>20ms={} >100ms={} >500ms={} | \
         dap: commands={} busy={}us max={}us (cmd {:#04x})",
        b.sched.max_late_us,
        b.sched.late_over_20ms,
        b.sched.late_over_100ms,
        b.sched.late_over_500ms,
        b.sched.dap_commands,
        b.sched.dap_busy_us,
        b.sched.dap_max_us,
        b.sched.dap_max_command,
    ));
    out
}

fn format_crash(c: &CrashRecord) -> String {
    format!(
        "{:?} {} boot(s) ago at uptime {:.3}s\n  {}:{} {}\n  pc={:#010x} lr={:#010x} cfsr={:#010x} hfsr={:#010x}",
        c.kind,
        c.boots_since,
        f64::from(c.uptime_ms) / 1000.0,
        c.file,
        c.line,
        c.message,
        c.pc,
        c.lr,
        c.cfsr,
        c.hfsr,
    )
}

/// The bridge records panics only, so the fault registers are left out.
fn format_bridge_crash(c: &CrashRecord) -> String {
    format!(
        "{:?} {} boot(s) ago at uptime {:.3}s\n  {}:{} {}",
        c.kind,
        c.boots_since,
        f64::from(c.uptime_ms) / 1000.0,
        c.file,
        c.line,
        c.message,
    )
}

fn format_window(w: &IsrWindow) -> String {
    let avg = |v: Option<u32>| v.map_or_else(|| "-".to_string(), |v| v.to_string());
    let load = w
        .load_percent()
        .map_or_else(|| "-".to_string(), |p| format!("{p}%"));
    format!(
        "#{} isr: n={} avg={} max={} over={} load={} | motion: n={} avg={} max={} | \
         interval: avg={} min={} max={} long={} short={} budget={} | \
         telem: push={} drop={} read={} | hall: state={:03b} edges={} overcap={}",
        w.window,
        w.isr.samples,
        avg(w.isr.average()),
        w.isr.max_cycles,
        w.overruns,
        load,
        w.motion.samples,
        avg(w.motion.average()),
        w.motion.max_cycles,
        avg(w.intervals.average()),
        w.intervals.min_cycles,
        w.intervals.max_cycles,
        w.intervals.long,
        w.intervals.short,
        w.budget_cycles,
        w.telemetry.pushed,
        w.telemetry.dropped,
        w.telemetry.read,
        w.hall.state,
        w.hall.edges,
        w.hall.overcaptures,
    )
}
