//! Connection flow of a compact window: after Connect the app shows the
//! "connecting" page until the host runtime reports a verified link, then
//! opens the main page (Ride, while the window is compact). Without a
//! verified link within [`CONNECT_TIMEOUT`] the attempt is cancelled and the
//! connection page shows why. A wide window goes straight to the workspace,
//! whose header shows the link state.
//!
//! While connected it also keeps the fault list in step with the fault count
//! in slow telemetry, so the Ride faults card can color by severity.

use super::{App, ride};
use slint::{ComponentHandle, SharedString};
use std::cell::Cell;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// Time allowed from Connect to the first verified handshake.
pub(super) const CONNECT_TIMEOUT: Duration = Duration::from_secs(20);
const TICK: Duration = Duration::from_millis(200);
/// Minimum spacing of fault re-queries when the telemetry count disagrees
/// with the last snapshot.
const FAULT_RESYNC_INTERVAL: Duration = Duration::from_secs(2);

/// When the current connection attempt started (`None` = not connecting).
pub(super) type ConnectStart = Rc<Cell<Option<Instant>>>;

/// Wire the connection watcher. Keep the returned timer alive for the app
/// lifetime.
pub(super) fn bind(
    app: &App,
    connected: &Arc<AtomicBool>,
    start: &ConnectStart,
    wide_window: &Arc<AtomicBool>,
) -> slint::Timer {
    app.set_connect_timeout(CONNECT_TIMEOUT.as_secs() as i32);
    let weak = app.as_weak();
    let connected = connected.clone();
    let start = start.clone();
    let wide_window = wide_window.clone();
    let mut last_fault_query: Option<Instant> = None;
    let timer = slint::Timer::default();
    timer.start(slint::TimerMode::Repeated, TICK, move || {
        let Some(app) = weak.upgrade() else { return };
        wide_window.store(!app.get_compact(), Ordering::Relaxed);
        let is_connected = connected.load(Ordering::Relaxed);
        if app.get_page() == "connecting" {
            let Some(t0) = start.get() else { return };
            if is_connected {
                start.set(None);
                app.set_connect_detail(SharedString::new());
                app.set_page("main".into());
                // The window may have been resized while connecting.
                if app.get_compact() {
                    app.set_active_tab(ride::RIDE_TAB);
                }
                app.invoke_faults_refresh();
                last_fault_query = Some(Instant::now());
                return;
            }
            let elapsed = t0.elapsed();
            app.set_connect_elapsed(elapsed.as_secs() as i32);
            if elapsed >= CONNECT_TIMEOUT {
                start.set(None);
                let detail = app.get_connect_detail();
                let target = app.get_connect_target();
                tracing::warn!("No verified link to {target} within {CONNECT_TIMEOUT:?}");
                // Shuts the runtime down and returns to the connection page.
                app.invoke_disconnect_device();
                let mut text = format!(
                    "Could not connect to {target} within {} s.",
                    CONNECT_TIMEOUT.as_secs()
                );
                if !detail.is_empty() {
                    text.push_str(&format!(" Last message: {detail}"));
                }
                app.set_error_text(text.into());
                app.set_connect_detail(SharedString::new());
            }
            return;
        }
        start.set(None);

        // The device pushes a snapshot on every fault change; re-query if the
        // telemetry count still disagrees (e.g. a push was missed).
        if is_connected
            && app.get_page() == "main"
            && app.get_ride_fault_count() != app.get_fault_total()
            && last_fault_query.is_none_or(|t| t.elapsed() >= FAULT_RESYNC_INTERVAL)
        {
            last_fault_query = Some(Instant::now());
            app.invoke_faults_refresh();
        }
    });
    timer
}
