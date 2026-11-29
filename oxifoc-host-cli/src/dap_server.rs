//! `dap-server`: a local CMSIS-DAP/TCP port (OpenOCD's framing, as probe-rs
//! speaks it) whose packets travel to the bridge's SWD probe over Ergot, on
//! whatever link the host uses. No Wi-Fi and no arming.

use std::{
    io::{Read, Write},
    net::{TcpListener, TcpStream},
};

use anyhow::{Context, Result};
use heapless::Vec as Packet;
use oxifoc_core::types::swd_dap::{PACKET_SIZE, SwdDapRequest, SwdDapResponse};
use oxifoc_host_lib::{CommandSender, ops::swd_dap::Client};

const HEADER_LEN: usize = 8;
const SIGNATURE: &[u8; 4] = b"DAP\0";
const TYPE_REQUEST: u8 = 1;
const TYPE_RESPONSE: u8 = 2;

/// Serve the port until an error; `dap-server` and `--dap-port` both run it.
pub fn run(cmd: &CommandSender, port: u16) -> Result<()> {
    let listener =
        TcpListener::bind(("127.0.0.1", port)).with_context(|| format!("listen on port {port}"))?;
    eprintln!(
        "CMSIS-DAP over Ergot on 127.0.0.1:{port}; use probe-rs --probe tcp://cmsis-dap@127.0.0.1:{port}"
    );
    let mut client = Client { cmd, target: None };
    for stream in listener.incoming() {
        let stream = stream.context("accept a CMSIS-DAP client")?;
        let peer = stream.peer_addr().ok();
        let _ = stream.set_nodelay(true);
        match session(&mut client, stream) {
            Ok(packets) => eprintln!("{peer:?}: closed after {packets} packets"),
            Err(error) => eprintln!("{peer:?}: {error:#}"),
        }
        let _ = client.request(SwdDapRequest::Close);
    }
    Ok(())
}

/// Forward one client's packets until it disconnects; returns their count.
fn session(client: &mut Client<'_>, mut stream: TcpStream) -> Result<u64> {
    let mut packets = 0;
    let mut header = [0; HEADER_LEN];
    loop {
        if stream.read_exact(&mut header).is_err() {
            return Ok(packets);
        }
        let len = usize::from(u16::from_le_bytes([header[4], header[5]]));
        anyhow::ensure!(
            &header[..4] == SIGNATURE
                && header[6] == TYPE_REQUEST
                && (1..=PACKET_SIZE).contains(&len),
            "malformed CMSIS-DAP header {header:02x?}"
        );
        let mut packet = [0; PACKET_SIZE];
        stream.read_exact(&mut packet[..len])?;
        let request = SwdDapRequest::Packet(
            Packet::from_slice(&packet[..len]).map_err(|_| anyhow::anyhow!("packet too long"))?,
        );
        let reply = match client.request(request) {
            Ok(SwdDapResponse::Packet(reply)) => reply,
            Ok(SwdDapResponse::Busy) => {
                anyhow::bail!("the probe pins are busy (a Wi-Fi SWD session or the flasher)")
            }
            Ok(other) => anyhow::bail!("bridge answered {other:?}"),
            Err(error) => {
                client.target = None;
                return Err(error);
            }
        };
        let mut frame = Vec::with_capacity(HEADER_LEN + reply.len());
        frame.extend_from_slice(SIGNATURE);
        frame.extend_from_slice(&(reply.len() as u16).to_le_bytes());
        frame.extend_from_slice(&[TYPE_RESPONSE, 0]);
        frame.extend_from_slice(&reply);
        stream.write_all(&frame)?;
        packets += 1;
    }
}
