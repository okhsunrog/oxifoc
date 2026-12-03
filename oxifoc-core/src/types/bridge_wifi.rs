//! Switching the bridge's Wi-Fi station on and off (`cmd/bridge_wifi`).
//!
//! Wi-Fi and BLE share the bridge's radio: a station looking for an access
//! point that is not there keeps scanning and delays BLE. Off, the bridge
//! leaves the network and stops connecting; the setting is kept across
//! restarts.

use postcard_schema::Schema;
use serde::{Deserialize, Serialize};

// postcard encodes the variant index — append only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Schema)]
pub enum WifiRequest {
    Status,
    Set { enabled: bool },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Schema)]
pub struct WifiStatus {
    pub enabled: bool,
    /// Associated with the access point now.
    pub connected: bool,
    /// This image has Wi-Fi credentials built in.
    pub available: bool,
}

// postcard encodes the variant index — append only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Schema)]
pub enum WifiResponse {
    Status(WifiStatus),
    /// The setting could not be saved; it applies until the next restart.
    NotSaved(WifiStatus),
}
