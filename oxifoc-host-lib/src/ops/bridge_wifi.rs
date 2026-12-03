//! The bridge's Wi-Fi switch (`cmd/bridge_wifi`).

use anyhow::{Context, Result};
use oxifoc_core::types::bridge_wifi::{WifiRequest, WifiResponse};

use crate::{CommandSender, HostCommand};

/// Read the Wi-Fi state, or switch it (the bridge saves the setting).
pub fn request(cmd: &CommandSender, request: WifiRequest) -> Result<WifiResponse> {
    let (tx, rx) = tokio::sync::oneshot::channel();
    cmd.send(HostCommand::BridgeWifi(request, tx))
        .context("send bridge Wi-Fi request")?;
    rx.blocking_recv()
        .context("backend dropped the bridge Wi-Fi request")?
        .context("bridge Wi-Fi request failed")
}
