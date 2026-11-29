//! `swd-flash`: program the controller from the bridge over its SWD pins.
//!
//! The image goes to the bridge over whatever link the host uses (USB, BLE,
//! Wi-Fi); the bridge then erases, writes and verifies the flash itself, so
//! no SWD round trip crosses that link.

use std::{
    fs,
    path::Path,
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result, bail, ensure};
use heapless::Vec as Chunk;
use object::{
    Endianness,
    elf::{FileHeader32, PT_LOAD},
    read::elf::{FileHeader, ProgramHeader},
};
use oxifoc_core::types::swd_flash::{
    CHUNK_SIZE, SwdFlashError, SwdFlashRequest, SwdFlashResponse, SwdFlashStatus,
};
use oxifoc_host_lib::{HostRuntime, ops::swd_flash::Client};
use serde_json::json;
use sha2::{Digest as _, Sha256};

use crate::emit;

/// Flash the bridge may program (sectors 0-9 of the STM32F405).
const FLASH: std::ops::Range<u32> = 0x0800_0000..0x080c_0000;

pub fn run(runtime: &HostRuntime, elf: &Path, wait: Duration, json: bool) -> Result<()> {
    let (address, image) = flash_image(elf)?;
    let length = u32::try_from(image.len())?;
    let digest: [u8; 32] = Sha256::digest(&image).into();
    let mut client = Client {
        cmd: &runtime.cmd_tx,
        target: None,
    };

    let started = Instant::now();
    let reply = first_request(
        &mut client,
        SwdFlashRequest::Begin {
            address,
            length,
            digest,
        },
        wait,
    )?;
    let SwdFlashResponse::Received { mut offset } = reply else {
        bail!("bridge refused the image: {reply:?}");
    };
    if !json {
        eprintln!("Uploading {length} bytes for {address:#010x} to the bridge.");
    }
    while offset < length {
        let end = (offset + CHUNK_SIZE as u32).min(length);
        let data = Chunk::from_slice(&image[offset as usize..end as usize])
            .map_err(|_| anyhow::anyhow!("invalid chunk length"))?;
        match request(&mut client, SwdFlashRequest::Chunk { offset, data })? {
            SwdFlashResponse::Received { offset: confirmed } => {
                ensure!(
                    confirmed == end,
                    "bridge confirmed unexpected offset {confirmed}"
                );
                offset = confirmed;
            }
            reply => bail!("bridge rejected the chunk at byte {offset}: {reply:?}"),
        }
    }
    let uploaded = started.elapsed();
    if !json {
        eprintln!("Uploaded in {:.1} s; programming.", uploaded.as_secs_f64());
    }

    match request(&mut client, SwdFlashRequest::Program)? {
        SwdFlashResponse::Status(_) => {}
        reply => bail!("bridge did not start programming: {reply:?}"),
    }
    let mut last = None;
    let ms = loop {
        thread::sleep(Duration::from_millis(250));
        let SwdFlashResponse::Status(status) = request(&mut client, SwdFlashRequest::Status)?
        else {
            bail!("unexpected status reply");
        };
        if !json && last != Some(status) {
            match status {
                SwdFlashStatus::Erasing { index, count } if count > 0 => {
                    eprintln!("erasing sector {}/{count}", index + 1);
                }
                SwdFlashStatus::Programming { done, length } => {
                    eprintln!("programming {done}/{length}");
                }
                SwdFlashStatus::Verifying { done, length } => {
                    eprintln!("verifying {done}/{length}");
                }
                _ => {}
            }
        }
        last = Some(status);
        match status {
            SwdFlashStatus::Done { ms } => break ms,
            SwdFlashStatus::Failed(error) => bail!("programming failed: {}", describe(error)),
            _ => {}
        }
    };
    emit(
        json,
        json!({
            "address": address,
            "length": length,
            "upload_ms": uploaded.as_millis() as u64,
            "program_ms": ms,
            "total_ms": started.elapsed().as_millis() as u64,
        }),
        format!(
            "Programmed and verified {length} bytes at {address:#010x}: upload {:.1} s, \
             program {:.1} s; the controller was reset.",
            uploaded.as_secs_f64(),
            f64::from(ms) / 1000.0
        ),
    );
    Ok(())
}

fn describe(error: SwdFlashError) -> String {
    match error {
        SwdFlashError::Link => "the controller did not answer on SWD (wiring, power)".into(),
        SwdFlashError::Busy => "the probe pins are in use by a wireless SWD session".into(),
        SwdFlashError::Flash { status } => {
            format!("flash controller error, FLASH_SR={status:#010x}")
        }
        SwdFlashError::Verify => "the read-back does not match the image".into(),
        other => format!("{other:?}"),
    }
}

/// The first request waits for the bridge to appear.
fn first_request(
    client: &mut Client<'_>,
    request: SwdFlashRequest,
    wait: Duration,
) -> Result<SwdFlashResponse> {
    let deadline = Instant::now() + wait;
    loop {
        match client.request(request.clone()) {
            Ok(response) => return Ok(response),
            Err(_) if Instant::now() < deadline => {
                client.target = None;
                thread::sleep(Duration::from_millis(250));
            }
            Err(error) => return Err(error),
        }
    }
}

fn request(client: &mut Client<'_>, request: SwdFlashRequest) -> Result<SwdFlashResponse> {
    // Requests are idempotent: a repeated chunk is compared, not rewritten.
    let deadline = Instant::now() + Duration::from_secs(25);
    loop {
        match client.request(request.clone()) {
            Ok(response) => return Ok(response),
            Err(error) if Instant::now() >= deadline => return Err(error),
            Err(_) => {
                client.target = None;
                thread::sleep(Duration::from_millis(250));
            }
        }
    }
}

/// The ELF's loadable flash contents as one image from its lowest address,
/// gaps filled with the erased value, padded to whole words.
fn flash_image(path: &Path) -> Result<(u32, Vec<u8>)> {
    let data = fs::read(path).with_context(|| format!("read {}", path.display()))?;
    let header = FileHeader32::<Endianness>::parse(&*data).context("not a 32-bit ELF")?;
    let endian = header.endian()?;
    let mut segments = Vec::new();
    for segment in header.program_headers(endian, &*data)? {
        if segment.p_type(endian) != PT_LOAD || segment.p_filesz(endian) == 0 {
            continue;
        }
        let address = segment.p_paddr(endian);
        let bytes = segment
            .data(endian, &*data)
            .map_err(|()| anyhow::anyhow!("segment data out of the file"))?;
        if FLASH.contains(&address) {
            segments.push((address, bytes));
        }
    }
    ensure!(
        !segments.is_empty(),
        "the ELF has nothing to load into flash"
    );
    let start = segments
        .iter()
        .map(|(a, _)| *a)
        .min()
        .unwrap_or(FLASH.start)
        & !3;
    let end = segments
        .iter()
        .map(|(a, b)| a + b.len() as u32)
        .max()
        .unwrap_or(start);
    ensure!(
        end <= FLASH.end,
        "the image reaches {end:#010x}, past the configuration sectors at {:#010x}",
        FLASH.end
    );
    let mut image = vec![0xff; (end - start).next_multiple_of(4) as usize];
    for (address, bytes) in segments {
        let at = (address - start) as usize;
        image[at..at + bytes.len()].copy_from_slice(bytes);
    }
    Ok((start, image))
}
