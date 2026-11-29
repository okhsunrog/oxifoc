//! `cmd/swd_dap`: the probe's CMSIS-DAP packets over Ergot, so a debugger on
//! the host reaches it over the link the host already uses. The first packet
//! takes the probe pins; `Close`, or [`IDLE`] without a packet, gives them
//! back to the Wi-Fi CMSIS-DAP server and the flasher.

use core::pin::pin;

use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::MutexGuard};
use embassy_time::{Duration, Timer};
use heapless::Vec;
use oxifoc_core::{
    icd::SwdDapEndpoint,
    types::swd_dap::{PACKET_SIZE, SwdDapRequest, SwdDapResponse},
};

use super::{PinsLock, Processed, packet, pins, process};
use crate::transport::Stack;

const IDLE: Duration = Duration::from_secs(5);

/// A session in progress. The bit-banger drops first and returns the pins
/// to inputs before the lock is released.
struct Open {
    dap: pins::Session,
    _pins: MutexGuard<'static, CriticalSectionRawMutex, pins::Pins>,
}

#[embassy_executor::task]
pub async fn serve(router: &'static Stack, pins: &'static PinsLock, scratch: &'static mut [u8]) {
    // One queued request and the request copy in PSRAM: this task's storage
    // comes out of the main stack's internal RAM.
    let server = router.endpoints().bounded_server::<SwdDapEndpoint, 1>(None);
    let server = pin!(server);
    let mut handle = server.attach();
    let mut open: Option<Open> = None;
    loop {
        let was_open = open.is_some();
        let served = handle.serve(async |request: &SwdDapRequest| match request {
            SwdDapRequest::Close => {
                open = None;
                SwdDapResponse::Closed
            }
            SwdDapRequest::Packet(packet) => {
                if open.is_none() {
                    let Ok(mut guard) = pins.try_lock() else {
                        return SwdDapResponse::Busy;
                    };
                    let dap = guard.session();
                    open = Some(Open { dap, _pins: guard });
                }
                let Some(session) = open.as_mut() else {
                    return SwdDapResponse::Busy;
                };
                let request = &mut scratch[..packet.len()];
                request.copy_from_slice(packet);
                let mut response: Vec<u8, PACKET_SIZE> = Vec::new();
                let _ = response.resize(PACKET_SIZE, 0);
                let len = match process(&mut session.dap, request, &mut response) {
                    Some(Processed::Done(len)) => len,
                    Some(Processed::Delay(us)) => {
                        Timer::after_micros(u64::from(us)).await;
                        packet::ok(&mut response, request[0])
                    }
                    None => {
                        open = None;
                        return SwdDapResponse::Invalid;
                    }
                };
                response.truncate(len);
                SwdDapResponse::Packet(response)
            }
        });
        if was_open {
            if let Either::Second(()) = select(served, Timer::after(IDLE)).await {
                open = None;
            }
        } else {
            let _ = served.await;
        }
    }
}
