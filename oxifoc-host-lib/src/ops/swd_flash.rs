//! Requests to the bridge's controller flasher (`cmd/swd_flash`) over the
//! host's active Ergot transport.

use std::time::Duration;

use anyhow::{Context, Result, anyhow};
use ergot::{Address, net_stack::NetStackHandle, traits::Endpoint};
use oxifoc_core::{
    icd::SwdFlashEndpoint,
    types::swd_flash::{SwdFlashRequest, SwdFlashResponse},
};

use crate::{CommandSender, HostCommand, connection};

/// Keep the resolved address for a transfer so chunks cost one round trip.
pub struct Client<'a> {
    pub cmd: &'a CommandSender,
    pub target: Option<Address>,
}

impl Client<'_> {
    pub fn request(&mut self, request: SwdFlashRequest) -> Result<SwdFlashResponse> {
        let (tx, rx) = tokio::sync::oneshot::channel();
        self.cmd
            .send(HostCommand::SwdFlash(self.target, Box::new(request), tx))
            .context("send SWD flash request")?;
        let (target, response) = rx.blocking_recv().context("SWD flash response lost")??;
        self.target = Some(target);
        Ok(response)
    }
}

pub(crate) async fn request_on_link<NS>(
    ns: &NS,
    target: Option<Address>,
    request: &SwdFlashRequest,
) -> Result<(Address, SwdFlashResponse)>
where
    NS: NetStackHandle + Clone + Send + Sync + 'static,
{
    let target = match target {
        Some(addr) => addr,
        None => connection::resolve_bridge_addr(
            ns,
            SwdFlashEndpoint::REQ_KEY.to_bytes(),
            Duration::from_millis(500),
        )
        .await
        .context("no bridge serves the SWD flash endpoint")?,
    };
    let response = tokio::time::timeout(
        Duration::from_secs(3),
        ns.stack()
            .endpoints()
            .request::<SwdFlashEndpoint>(target, request, None),
    )
    .await
    .context("SWD flash request timed out")?
    .map_err(|err| anyhow!("SWD flash request failed: {err:?}"))?;
    Ok((target, response))
}
