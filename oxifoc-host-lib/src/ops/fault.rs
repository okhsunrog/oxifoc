//! Revision-safe fault queries and clears shared by CLI and GUI.

use anyhow::{Context, Result, bail};
use oxifoc_core::foc::fault::{FaultDetail, FaultRecord, GateDriverFlags, TemperatureSensor};
use oxifoc_core::foc::hall_sensor::HallFaultKind;
use oxifoc_core::types::{
    FaultClear, FaultClearTarget, FaultRequest, FaultResponse, FaultSnapshot, Keyed, ReqId,
};

use crate::{CommandSender, HostCommand, fault_channel};

fn next_fault_id() -> ReqId {
    use std::sync::atomic::{AtomicU64, Ordering};
    static CTR: std::sync::OnceLock<AtomicU64> = std::sync::OnceLock::new();
    let ctr = CTR.get_or_init(|| {
        let seed = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos() as u64;
        AtomicU64::new(seed | 1)
    });
    ReqId(ctr.fetch_add(1, Ordering::Relaxed))
}

fn request(cmd: &CommandSender, request: FaultRequest) -> Result<FaultResponse> {
    let (tx, rx) = fault_channel();
    cmd.send(HostCommand::Fault(request, tx))
        .context("send fault request")?;
    rx.blocking_recv()
        .context("backend dropped the fault request")?
        .context("fault request failed")
}

/// The fault's captured values as text ("" when there are none).
pub fn detail_text(detail: &FaultDetail) -> String {
    match *detail {
        FaultDetail::None => String::new(),
        FaultDetail::BusVoltage { vbus } => format!("vbus {:.2} V", vbus.value),
        FaultDetail::Temperature { sensor, temp_c_x10 } => {
            let sensor = match sensor {
                TemperatureSensor::Fet => "FET",
                TemperatureSensor::Motor => "motor",
            };
            match temp_c_x10 {
                Some(t) => format!("{sensor} {:.1} °C", f32::from(t) / 10.0),
                None => format!("{sensor} temperature"),
            }
        }
        FaultDetail::Hall(kind) => match kind {
            HallFaultKind::InvalidState => "invalid state (0/7): wiring or pull-up".into(),
            HallFaultKind::StaleAtSpeed => "edges stopped at speed: dead cable or sensor".into(),
            HallFaultKind::WireDead { mask } => {
                let wires: Vec<&str> = ["H1", "H2", "H3"]
                    .iter()
                    .enumerate()
                    .filter(|(bit, _)| mask & (1 << bit) != 0)
                    .map(|(_, name)| *name)
                    .collect();
                format!("dead wire: {}", wires.join(" "))
            }
            HallFaultKind::ErrorRate => "high error rate: bounce or EMI".into(),
        },
        FaultDetail::GateDriver { flags } => {
            let mut names = Vec::new();
            for (flag, name) in [
                (GateDriverFlags::GVDD_UNDERVOLTAGE, "GVDD undervoltage"),
                (GateDriverFlags::GVDD_OVERVOLTAGE, "GVDD overvoltage"),
                (GateDriverFlags::PVDD_UNDERVOLTAGE, "PVDD undervoltage"),
                (
                    GateDriverFlags::OVERTEMP_SHUTDOWN,
                    "overtemperature shutdown",
                ),
                (GateDriverFlags::OVERTEMP_WARNING, "overtemperature warning"),
            ] {
                if flags & flag != 0 {
                    names.push(name.to_string());
                }
            }
            for phase in 0..3u8 {
                for (low_side, side) in [(false, "high"), (true, "low")] {
                    if flags & GateDriverFlags::fet_overcurrent(phase, low_side) != 0 {
                        names.push(format!(
                            "phase {} {side}-side FET overcurrent",
                            (b'A' + phase) as char
                        ));
                    }
                }
            }
            names.join(", ")
        }
        FaultDetail::GateDriverConfigFailed => {
            "gate driver configuration failed; gate driver held off".into()
        }
    }
}

/// Read the fault history since boot (all pages).
pub fn history(cmd: &CommandSender) -> Result<Vec<FaultRecord>> {
    let mut records = Vec::new();
    let mut start = 0;
    loop {
        match request(cmd, FaultRequest::History { start })? {
            FaultResponse::History(page) => {
                records.extend(page.records);
                match page.next {
                    Some(next) => start = next,
                    None => return Ok(records),
                }
            }
            other => bail!("device answered {other:?} to a fault history request"),
        }
    }
}

/// Read the current complete fault snapshot.
pub fn query(cmd: &CommandSender) -> Result<FaultSnapshot> {
    match request(cmd, FaultRequest::Query)? {
        FaultResponse::Snapshot(snapshot) => Ok(snapshot),
        other => bail!("device answered {other:?} to a fault query"),
    }
}

/// Clear against the exact generation observed immediately before this call.
/// A concurrent add/refinement returns an error and is never silently cleared.
pub fn clear(cmd: &CommandSender, target: FaultClearTarget) -> Result<FaultSnapshot> {
    let observed = query(cmd)?;
    let id = next_fault_id();
    match request(
        cmd,
        FaultRequest::Clear(Keyed::new(
            id,
            FaultClear {
                expected_generation: observed.generation,
                target,
            },
        )),
    )? {
        FaultResponse::Cleared { req_id, snapshot } if req_id == id => Ok(snapshot),
        FaultResponse::Conflict(snapshot) => bail!(
            "fault state changed concurrently (observed generation {}, current {}); nothing was cleared",
            observed.generation,
            snapshot.generation,
        ),
        other => bail!("fault clear rejected: {other:?}"),
    }
}
