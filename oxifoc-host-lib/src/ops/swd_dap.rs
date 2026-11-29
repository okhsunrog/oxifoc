//! CMSIS-DAP packets to the bridge's SWD probe (`cmd/swd_dap`) over the
//! host's active Ergot transport.

use std::time::Duration;

use anyhow::{Context, Result, anyhow};
use ergot::{Address, net_stack::NetStackHandle, traits::Endpoint};
use oxifoc_core::{
    icd::SwdDapEndpoint,
    types::swd_dap::{SwdDapRequest, SwdDapResponse},
};

use crate::{CommandSender, HostCommand, connection};

/// Keep the resolved address for a transfer so chunks cost one round trip.
pub struct Client<'a> {
    pub cmd: &'a CommandSender,
    pub target: Option<Address>,
}

impl Client<'_> {
    pub fn request(&mut self, request: SwdDapRequest) -> Result<SwdDapResponse> {
        let (tx, rx) = tokio::sync::oneshot::channel();
        self.cmd
            .send(HostCommand::SwdDap(self.target, Box::new(request), tx))
            .context("send SWD DAP request")?;
        let (target, response) = rx.blocking_recv().context("SWD DAP response lost")??;
        self.target = Some(target);
        Ok(response)
    }
}

pub(crate) async fn request_on_link<NS>(
    ns: &NS,
    target: Option<Address>,
    request: &SwdDapRequest,
) -> Result<(Address, SwdDapResponse)>
where
    NS: NetStackHandle + Clone + Send + Sync + 'static,
{
    let target = match target {
        Some(addr) => addr,
        None => connection::resolve_bridge_addr(
            ns,
            SwdDapEndpoint::REQ_KEY.to_bytes(),
            Duration::from_millis(500),
        )
        .await
        .context("no bridge serves the SWD DAP endpoint")?,
    };
    let response = tokio::time::timeout(
        Duration::from_secs(3),
        ns.stack()
            .endpoints()
            .request::<SwdDapEndpoint>(target, request, None),
    )
    .await
    .context("SWD DAP request timed out")?
    .map_err(|err| anyhow!("SWD DAP request failed: {err:?}"))?;
    Ok((target, response))
}
