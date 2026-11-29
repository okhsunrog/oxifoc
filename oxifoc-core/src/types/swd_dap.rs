//! CMSIS-DAP packets to the bridge's SWD probe over Ergot (`cmd/swd_dap`).
//!
//! The host carries what a CMSIS-DAP client (probe-rs) sends to a local TCP
//! port to the bridge one packet at a time, and the bridge runs each through
//! the same probe as its Wi-Fi CMSIS-DAP server. The first packet takes the
//! probe pins; `Close`, or a few seconds without packets, releases them.

use heapless::Vec;
use postcard_schema::Schema;
use serde::{Deserialize, Serialize};

/// The probe's CMSIS-DAP packet size. A request or reply fits a USB or
/// Wi-Fi frame, not a BLE or CAN one.
pub const PACKET_SIZE: usize = 1024;

#[derive(Debug, Clone, Serialize, Deserialize, Schema)]
#[allow(
    clippy::large_enum_variant,
    reason = "bounded packets keep the wire type allocation-free"
)]
// postcard encodes the variant index — append only.
pub enum SwdDapRequest {
    Packet(Vec<u8, PACKET_SIZE>),
    /// Release the probe pins.
    Close,
}

#[derive(Debug, Clone, Serialize, Deserialize, Schema)]
#[allow(
    clippy::large_enum_variant,
    reason = "bounded packets keep the wire type allocation-free"
)]
// postcard encodes the variant index — append only.
pub enum SwdDapResponse {
    Packet(Vec<u8, PACKET_SIZE>),
    Closed,
    /// The pins are in use: a Wi-Fi CMSIS-DAP session or the flasher.
    Busy,
    /// The packet is malformed; the session was closed.
    Invalid,
    /// This bridge has no probe.
    Unavailable,
}
