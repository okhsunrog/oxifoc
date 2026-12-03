//! Faults UI integration.

use super::{App, FaultRow, SharedRuntime};
use oxifoc_core::foc::fault::FaultSeverity;
use oxifoc_core::types::{FaultCategory, FaultClearTarget, FaultSnapshot};
use oxifoc_host_lib::{HostRuntime, ops};
use slint::ComponentHandle;
use slint::{ModelRc, SharedString, VecModel};
use std::sync::Arc;
use std::thread;

/// FaultCategory ↔ stable discriminant (postcard variant index): used to
/// round-trip a category through the Slint model's `category-id` int so a
/// per-row "Clear" can rebuild the request. Append-only, matching the wire
/// enum order in `oxifoc_core::foc::fault::FaultCategory`.
fn fault_category_id(cat: FaultCategory) -> i32 {
    match cat {
        FaultCategory::None => 0,
        FaultCategory::OverCurrent => 1,
        FaultCategory::OverVoltage => 2,
        FaultCategory::UnderVoltage => 3,
        FaultCategory::OverTemp => 4,
        FaultCategory::DriverFault => 5,
        FaultCategory::HallError => 6,
        FaultCategory::Stall => 7,
        FaultCategory::CalibrationFault => 8,
        FaultCategory::CommTimeout => 9,
        FaultCategory::Derating => 10,
        FaultCategory::ConfigCorrupt => 11,
        FaultCategory::ObserverNonFinite => 12,
    }
}

fn fault_category_from_id(id: i32) -> Option<FaultCategory> {
    Some(match id {
        1 => FaultCategory::OverCurrent,
        2 => FaultCategory::OverVoltage,
        3 => FaultCategory::UnderVoltage,
        4 => FaultCategory::OverTemp,
        5 => FaultCategory::DriverFault,
        6 => FaultCategory::HallError,
        7 => FaultCategory::Stall,
        8 => FaultCategory::CalibrationFault,
        9 => FaultCategory::CommTimeout,
        10 => FaultCategory::Derating,
        11 => FaultCategory::ConfigCorrupt,
        12 => FaultCategory::ObserverNonFinite,
        _ => return None,
    })
}

/// Severity rank for the UI: 0 warning, 1 graceful stop, 2 kill.
fn severity_level(severity: FaultSeverity) -> i32 {
    match severity {
        FaultSeverity::Warning => 0,
        FaultSeverity::GracefulStop => 1,
        FaultSeverity::Kill => 2,
    }
}

/// Render a device fault snapshot into Slint rows + the active total.
fn faults_to_rows(resp: &FaultSnapshot) -> (Vec<FaultRow>, i32) {
    let rows = resp
        .faults
        .iter()
        .map(|f| FaultRow {
            category: SharedString::from(format!("{:?}", f.category)),
            severity: SharedString::from(format!("{:?}", f.severity)),
            details: SharedString::from(ops::fault::detail_text(&f.detail)),
            category_id: fault_category_id(f.category),
            severity_level: severity_level(f.severity),
        })
        .collect();
    (rows, i32::from(resp.total))
}

/// Push a fault snapshot into the UI model (call from the event loop).
pub(super) fn apply_faults(app: &App, resp: &FaultSnapshot) {
    let (rows, total) = faults_to_rows(resp);
    // Worst listed severity; -1 when nothing is listed.
    let worst = rows.iter().map(|r| r.severity_level).max().unwrap_or(-1);
    app.set_faults(ModelRc::new(VecModel::from(rows)));
    app.set_fault_total(total);
    app.set_fault_worst(worst);
}

/// Forget the previous session's faults (call from the event loop).
pub(super) fn reset_faults(app: &App) {
    app.set_faults(ModelRc::new(VecModel::<FaultRow>::default()));
    app.set_fault_total(0);
    app.set_fault_worst(-1);
    app.set_fault_status(SharedString::new());
    app.set_ride_fault_count(0);
}

/// Issue a fault query/clear off-thread (no runtime mutex held during the
/// wait) and apply the device's reply snapshot to the UI model.
fn send_fault_request(
    rt: &Arc<std::sync::Mutex<Option<HostRuntime>>>,
    weak: &slint::Weak<App>,
    clear: Option<FaultClearTarget>,
) {
    let cmd_tx = {
        let guard = rt.lock().unwrap();
        match guard.as_ref() {
            Some(r) => r.cmd_tx.clone(),
            None => {
                if let Some(app) = weak.upgrade() {
                    app.set_fault_status(SharedString::from("Not connected"));
                }
                return;
            }
        }
    };
    if let Some(app) = weak.upgrade() {
        app.set_fault_status(SharedString::from(if clear.is_some() {
            "Clearing…"
        } else {
            "Refreshing…"
        }));
    }
    let weak = weak.clone();
    thread::spawn(move || {
        let result = match clear {
            Some(target) => ops::fault::clear(&cmd_tx, target),
            None => ops::fault::query(&cmd_tx),
        };
        match result {
            Ok(snapshot) => {
                let status = if clear.is_some() && snapshot.total > 0 {
                    "Some faults are still active: their cause is still present."
                } else {
                    ""
                };
                let _ = weak.upgrade_in_event_loop(move |app| {
                    apply_faults(&app, &snapshot);
                    app.set_fault_status(SharedString::from(status));
                });
            }
            Err(error) => {
                tracing::warn!("Fault operation failed: {error:#}");
                let status = SharedString::from(format!("Fault request failed: {error:#}"));
                // A conflict means nothing was cleared; refresh so the UI
                // shows the concurrent fault that protected the operation.
                let snapshot = ops::fault::query(&cmd_tx).ok();
                let _ = weak.upgrade_in_event_loop(move |app| {
                    if let Some(snapshot) = snapshot {
                        apply_faults(&app, &snapshot);
                    }
                    app.set_fault_status(status);
                });
            }
        }
    });
}

pub(super) fn bind(app: &App, runtime: &SharedRuntime) {
    // ── Faults: refresh / clear-all / clear-one ──────────────────────────────
    {
        let rt = runtime.clone();
        let weak = app.as_weak();
        app.on_faults_refresh(move || {
            send_fault_request(&rt, &weak, None);
        });
    }
    {
        let rt = runtime.clone();
        let weak = app.as_weak();
        app.on_clear_faults(move || {
            send_fault_request(&rt, &weak, Some(FaultClearTarget::All));
        });
    }
    {
        let rt = runtime.clone();
        let weak = app.as_weak();
        app.on_clear_fault_category(move |id| {
            if let Some(cat) = fault_category_from_id(id) {
                send_fault_request(&rt, &weak, Some(FaultClearTarget::Category(cat)));
            }
        });
    }
}
