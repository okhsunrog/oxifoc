//! Bridge diagnostics, served as `req/bridge_diag`: the counters of the links
//! the bridge carries and its own crash record, reachable over BLE even when
//! the controller is silent.

use core::pin::pin;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use oxifoc_core::icd::BridgeDiagEndpoint;
use oxifoc_core::types::diag::{
    BleLinkDiag, BridgeDiag, BridgeDiagRequest, BridgeDiagResponse, HeapDiag, RelayDiag, SchedDiag,
    SpiLinkDiag, UsbLinkDiag, WifiLinkDiag,
};

use crate::{
    crash, relay,
    transport::{BLE_LINKS, Stack, spi, usb},
};

/// Counters of one BLE central slot.
pub struct BleCounters {
    pub connected: AtomicBool,
    pub trusted: AtomicBool,
    pub connects: AtomicU32,
    pub disconnects: AtomicU32,
    pub last_disconnect_reason: AtomicU8,
    pub untrusted_drops: AtomicU32,
    pub notify_errors: AtomicU32,
    pub dropped: AtomicU32,
}

impl BleCounters {
    const fn new() -> Self {
        Self {
            connected: AtomicBool::new(false),
            trusted: AtomicBool::new(false),
            connects: AtomicU32::new(0),
            disconnects: AtomicU32::new(0),
            last_disconnect_reason: AtomicU8::new(0),
            untrusted_drops: AtomicU32::new(0),
            notify_errors: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
        }
    }

    pub fn bump(counter: &AtomicU32) {
        counter.fetch_add(1, Ordering::Relaxed);
    }

    fn snapshot(&self) -> BleLinkDiag {
        BleLinkDiag {
            connected: self.connected.load(Ordering::Relaxed),
            trusted: self.trusted.load(Ordering::Relaxed),
            connects: self.connects.load(Ordering::Relaxed),
            disconnects: self.disconnects.load(Ordering::Relaxed),
            last_disconnect_reason: self.last_disconnect_reason.load(Ordering::Relaxed),
            untrusted_drops: self.untrusted_drops.load(Ordering::Relaxed),
            notify_errors: self.notify_errors.load(Ordering::Relaxed),
            dropped: self.dropped.load(Ordering::Relaxed),
        }
    }
}

pub static BLE: [BleCounters; BLE_LINKS] = [const { BleCounters::new() }; BLE_LINKS];

/// The bridge's raw reset-reason code, recorded at boot.
pub static RESET_REASON: AtomicU8 = AtomicU8::new(0);

fn snapshot() -> BridgeDiag {
    let load = |counter: &AtomicU32| counter.load(Ordering::Relaxed);
    BridgeDiag {
        uptime_ms: embassy_time::Instant::now().as_millis(),
        reset_reason: RESET_REASON.load(Ordering::Relaxed),
        spi: SpiLinkDiag {
            slots: load(&spi::SPI_LINK_SLOTS),
            errors: load(&spi::SPI_LINK_ERRORS),
            length_errors: load(&spi::SPI_RX_LENGTH_ERRORS),
            crc_errors: load(&spi::SPI_RX_CRC_ERRORS),
            header_errors: load(&spi::SPI_RX_HEADER_ERRORS),
            peer_boots: load(&spi::SPI_PEER_BOOTS),
        },
        usb: UsbLinkDiag {
            dropped: load(&usb::USB_DROPPED),
            write_errors: load(&usb::USB_WRITE_ERRORS),
            max_grant: load(&usb::USB_MAX_GRANT),
        },
        ble: core::array::from_fn(|link| BLE[link].snapshot()),
        wifi: wifi(),
        heap: heap(),
        relay: RelayDiag {
            envelopes: load(&relay::ENVELOPES_SENT),
            bytes_in: load(&relay::BYTES_IN),
            bytes_out: load(&relay::BYTES_OUT),
            missed: load(&relay::MISSED),
            dropped: load(&relay::DROPPED),
            busy_us: load(&relay::BUSY_US),
        },
        sched: SchedDiag {
            max_late_us: load(&SCHED_MAX_LATE_US),
            late_over_20ms: load(&SCHED_LATE[0]),
            late_over_100ms: load(&SCHED_LATE[1]),
            late_over_500ms: load(&SCHED_LATE[2]),
            dap_commands: load(&DAP_COMMANDS),
            dap_busy_us: load(&DAP_BUSY_US),
            dap_max_us: load(&DAP_MAX_US),
            dap_max_command: DAP_MAX_COMMAND.load(Ordering::Relaxed),
        },
    }
}

pub static SCHED_MAX_LATE_US: AtomicU32 = AtomicU32::new(0);
/// Wake-ups later than each of [`SCHED_LATE_BOUNDS_US`].
pub static SCHED_LATE: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
const SCHED_LATE_BOUNDS_US: [u32; 3] = [20_000, 100_000, 500_000];
pub static DAP_COMMANDS: AtomicU32 = AtomicU32::new(0);
pub static DAP_BUSY_US: AtomicU32 = AtomicU32::new(0);
pub static DAP_MAX_US: AtomicU32 = AtomicU32::new(0);
pub static DAP_MAX_COMMAND: AtomicU8 = AtomicU8::new(0);

/// Record one CMSIS-DAP command that ran for `us`.
pub fn note_dap_command(command: u8, us: u32) {
    DAP_COMMANDS.fetch_add(1, Ordering::Relaxed);
    DAP_BUSY_US.fetch_add(us, Ordering::Relaxed);
    if us > DAP_MAX_US.fetch_max(us, Ordering::Relaxed) {
        DAP_MAX_COMMAND.store(command, Ordering::Relaxed);
    }
}

/// Wake every 10 ms at the top task priority and record how late.
#[embassy_executor::task]
pub async fn sched_watch() {
    const PERIOD: embassy_time::Duration = embassy_time::Duration::from_millis(10);
    let mut due = embassy_time::Instant::now() + PERIOD;
    loop {
        embassy_time::Timer::at(due).await;
        let now = embassy_time::Instant::now();
        let late = now.saturating_duration_since(due).as_micros() as u32;
        SCHED_MAX_LATE_US.fetch_max(late, Ordering::Relaxed);
        for (count, bound) in SCHED_LATE.iter().zip(SCHED_LATE_BOUNDS_US) {
            if late > bound {
                count.fetch_add(1, Ordering::Relaxed);
            }
        }
        due = now + PERIOD;
    }
}

fn heap() -> HeapDiag {
    let stats = esp_alloc::HEAP.stats();
    HeapDiag {
        size: stats.size as u32,
        free: stats.size.saturating_sub(stats.current_usage) as u32,
        lowest_free: stats.size.saturating_sub(stats.max_usage) as u32,
    }
}

#[cfg(feature = "wifi")]
fn wifi() -> WifiLinkDiag {
    use crate::transport::tcp;
    WifiLinkDiag {
        connected: tcp::CONNECTED.load(Ordering::Relaxed),
        connects: tcp::CONNECTS.load(Ordering::Relaxed),
        dropped: tcp::DROPPED.load(Ordering::Relaxed),
        max_backlog: tcp::MAX_BACKLOG.load(Ordering::Relaxed),
        signal_dbm: crate::wifi::signal_dbm(),
    }
}

#[cfg(not(feature = "wifi"))]
fn wifi() -> WifiLinkDiag {
    WifiLinkDiag::default()
}

/// Serve `req/bridge_diag`.
pub async fn server(stack: &'static Stack) {
    let server = stack
        .endpoints()
        .bounded_server::<BridgeDiagEndpoint, 2>(Some("bridge_diag"));
    let server = pin!(server);
    let mut handle = server.attach();
    loop {
        let _ = handle
            .serve(|request: &BridgeDiagRequest| {
                let reply = match request {
                    BridgeDiagRequest::Links => BridgeDiagResponse::Links(snapshot()),
                    BridgeDiagRequest::Crash => BridgeDiagResponse::Crash(crash::read()),
                    BridgeDiagRequest::ClearCrash => {
                        crash::clear();
                        BridgeDiagResponse::Crash(None)
                    }
                };
                async move { reply }
            })
            .await;
    }
}
