//! `cmd/swd_flash`: take a controller image into PSRAM and program it into
//! the STM32F405's flash over the probe pins, without a host in the loop.
//!
//! The image is written through the AHB-AP with the flash controller in
//! 32-bit programming mode; no flash algorithm runs on the target. Only the
//! sectors the image covers are erased, and nothing at or past the
//! configuration sectors (10 and 11) is accepted.

use core::{cell::Cell, cell::RefCell, pin::pin};

use embassy_executor::Spawner;
use embassy_futures::yield_now;
use embassy_sync::{
    blocking_mutex::{Mutex as BlockingMutex, raw::CriticalSectionRawMutex},
    signal::Signal,
};
use embassy_time::{Duration, Instant, Timer};
use oxifoc_core::{
    icd::SwdFlashEndpoint,
    types::swd_flash::{
        CHUNK_SIZE, Digest, SwdFlashError, SwdFlashRequest, SwdFlashResponse, SwdFlashStatus,
    },
};
use sha2::{Digest as _, Sha256};

use super::{
    PinsLock,
    local::{BLOCK_WORDS, LinkError, Local},
    pins,
};
use crate::transport::Stack;

/// Flash the bridge may program: sectors 0 to 9 of the 1 MiB part.
const FLASH_START: u32 = 0x0800_0000;
const FLASH_END: u32 = 0x080c_0000;
/// Largest image, and the PSRAM it takes.
pub const IMAGE_CAPACITY: usize = (FLASH_END - FLASH_START) as usize;
const SCRATCH_LEN: usize = 2 * 1024;
/// PSRAM the flasher needs: the image and the DAP packet buffers.
pub const MEMORY_LEN: usize = IMAGE_CAPACITY + SCRATCH_LEN;

/// SWCLK while programming. The bit-banger reaches about 0.8 MHz of it.
const CLOCK_HZ: u32 = 2_000_000;

const FLASH_KEYR: u32 = 0x4002_3c04;
const FLASH_SR: u32 = 0x4002_3c0c;
const FLASH_CR: u32 = 0x4002_3c10;
const SR_BSY: u32 = 1 << 16;
/// OPERR, WRPERR, PGAERR, PGPERR, PGSERR.
const SR_ERRORS: u32 = 0xf2;
const CR_PG: u32 = 1 << 0;
const CR_SER: u32 = 1 << 1;
const CR_PSIZE_X32: u32 = 2 << 8;
const CR_STRT: u32 = 1 << 16;
const CR_LOCK: u32 = 1 << 31;

const DHCSR: u32 = 0xe000_edf0;
const DEMCR: u32 = 0xe000_edfc;
const AIRCR: u32 = 0xe000_ed0c;
const DBGKEY: u32 = 0xa05f_0000;
const C_DEBUGEN: u32 = 1 << 0;
const C_HALT: u32 = 1 << 1;
const S_HALT: u32 = 1 << 17;
const VC_CORERESET: u32 = 1 << 0;
const SYSRESETREQ: u32 = 0x05fa_0004;

/// Start addresses of the sectors the bridge may erase, and the end.
const SECTORS: [u32; 11] = [
    0x0800_0000,
    0x0800_4000,
    0x0800_8000,
    0x0800_c000,
    0x0801_0000,
    0x0802_0000,
    0x0804_0000,
    0x0806_0000,
    0x0808_0000,
    0x080a_0000,
    FLASH_END,
];

struct Upload {
    address: u32,
    length: u32,
    digest: Digest,
    received: u32,
    hash: Sha256,
}

struct State {
    status: SwdFlashStatus,
    upload: Option<Upload>,
    /// The image memory; lent to the programming task while it runs.
    image: Option<&'static mut [u8]>,
}

static STATE: BlockingMutex<CriticalSectionRawMutex, RefCell<State>> =
    BlockingMutex::new(RefCell::new(State {
        status: SwdFlashStatus::Idle,
        upload: None,
        image: None,
    }));

struct Job {
    address: u32,
    length: u32,
    digest: Digest,
    image: &'static mut [u8],
}

static JOB: Signal<CriticalSectionRawMutex, Job> = Signal::new();

fn set_status(status: SwdFlashStatus) {
    STATE.lock(|state| state.borrow_mut().status = status);
}

pub fn start(
    spawner: Spawner,
    router: &'static Stack,
    pins: &'static PinsLock,
    memory: &'static mut [u8],
) {
    let available = memory.len() >= MEMORY_LEN;
    if available {
        let (image, scratch) = memory.split_at_mut(IMAGE_CAPACITY);
        STATE.lock(|state| state.borrow_mut().image = Some(image));
        spawner.spawn(
            program_task(pins, &mut scratch[..SCRATCH_LEN])
                .expect("SWD flash task is spawned once"),
        );
    } else {
        log::warn!("SWD flashing needs {MEMORY_LEN} bytes of PSRAM; it is off");
    }
    spawner.spawn(serve(router, available).expect("SWD flash server is spawned once"));
}

#[embassy_executor::task]
async fn serve(router: &'static Stack, available: bool) {
    let server = router
        .endpoints()
        .bounded_server::<SwdFlashEndpoint, 2>(None);
    let server = pin!(server);
    let mut handle = server.attach();
    loop {
        let _ = handle
            .serve(|request: &SwdFlashRequest| {
                let reply = if available {
                    handle_request(request)
                } else {
                    SwdFlashResponse::Error(SwdFlashError::Unavailable)
                };
                async move { reply }
            })
            .await;
    }
}

fn handle_request(request: &SwdFlashRequest) -> SwdFlashResponse {
    STATE.lock(|state| {
        let mut state = state.borrow_mut();
        let busy = state.image.is_none();
        match request {
            SwdFlashRequest::Status => SwdFlashResponse::Status(state.status),
            _ if busy => SwdFlashResponse::Error(SwdFlashError::Busy),
            SwdFlashRequest::Begin {
                address,
                length,
                digest,
            } => begin(&mut state, *address, *length, *digest),
            SwdFlashRequest::Chunk { offset, data } => chunk(&mut state, *offset, data),
            SwdFlashRequest::Program => program(&mut state),
            SwdFlashRequest::Abort => {
                state.upload = None;
                state.status = SwdFlashStatus::Idle;
                SwdFlashResponse::Aborted
            }
        }
    })
}

fn begin(state: &mut State, address: u32, length: u32, digest: Digest) -> SwdFlashResponse {
    if let Some(upload) = &state.upload
        && (upload.address, upload.length, upload.digest) == (address, length, digest)
    {
        return SwdFlashResponse::Received {
            offset: upload.received,
        };
    }
    let end = address.checked_add(length);
    if length == 0
        || !length.is_multiple_of(4)
        || !address.is_multiple_of(4)
        || address < FLASH_START
        || end.is_none_or(|end| end > FLASH_END)
    {
        return SwdFlashResponse::Error(SwdFlashError::OutOfRange);
    }
    state.upload = Some(Upload {
        address,
        length,
        digest,
        received: 0,
        hash: Sha256::new(),
    });
    state.status = SwdFlashStatus::Receiving {
        received: 0,
        length,
    };
    SwdFlashResponse::Received { offset: 0 }
}

fn chunk(state: &mut State, offset: u32, data: &[u8]) -> SwdFlashResponse {
    let State {
        upload,
        image,
        status,
    } = state;
    let (Some(upload), Some(image)) = (upload.as_mut(), image.as_mut()) else {
        return SwdFlashResponse::Error(SwdFlashError::NoUpload);
    };
    let start = offset as usize;
    let end = start + data.len();
    if offset < upload.received && end <= upload.received as usize {
        // A repeat of a chunk whose reply was lost.
        return if image[start..end] == *data {
            SwdFlashResponse::Received {
                offset: upload.received,
            }
        } else {
            SwdFlashResponse::Error(SwdFlashError::UnexpectedOffset)
        };
    }
    if offset != upload.received || end > upload.length as usize || data.len() > CHUNK_SIZE {
        return SwdFlashResponse::Error(SwdFlashError::UnexpectedOffset);
    }
    image[start..end].copy_from_slice(data);
    upload.hash.update(data);
    upload.received = end as u32;
    *status = SwdFlashStatus::Receiving {
        received: upload.received,
        length: upload.length,
    };
    SwdFlashResponse::Received {
        offset: upload.received,
    }
}

fn program(state: &mut State) -> SwdFlashResponse {
    let Some(upload) = state.upload.take() else {
        return SwdFlashResponse::Error(SwdFlashError::NoUpload);
    };
    if upload.received != upload.length {
        state.upload = Some(upload);
        return SwdFlashResponse::Error(SwdFlashError::UnexpectedOffset);
    }
    let digest: Digest = upload.hash.clone().finalize().into();
    if digest != upload.digest {
        state.status = SwdFlashStatus::Failed(SwdFlashError::DigestMismatch);
        return SwdFlashResponse::Error(SwdFlashError::DigestMismatch);
    }
    let Some(image) = state.image.take() else {
        state.upload = Some(upload);
        return SwdFlashResponse::Error(SwdFlashError::Busy);
    };
    state.status = SwdFlashStatus::Erasing { index: 0, count: 0 };
    JOB.signal(Job {
        address: upload.address,
        length: upload.length,
        digest: upload.digest,
        image,
    });
    SwdFlashResponse::Status(state.status)
}

#[embassy_executor::task]
async fn program_task(pins: &'static PinsLock, scratch: &'static mut [u8]) {
    loop {
        let job = JOB.wait().await;
        let started = Instant::now();
        let result = match pins.try_lock() {
            Ok(mut pins) => run(&mut pins, scratch, &job).await,
            Err(_) => Err(SwdFlashError::Busy),
        };
        let status = match result {
            Ok(()) => {
                log::info!("SWD flash: {} bytes programmed", job.length);
                SwdFlashStatus::Done {
                    ms: started.elapsed().as_millis() as u32,
                }
            }
            Err(error) => {
                log::warn!("SWD flash failed: {error:?}");
                SwdFlashStatus::Failed(error)
            }
        };
        STATE.lock(|state| {
            let mut state = state.borrow_mut();
            state.status = status;
            state.image = Some(job.image);
        });
    }
}

impl From<LinkError> for SwdFlashError {
    fn from(_: LinkError) -> Self {
        Self::Link
    }
}

async fn run(pins: &mut pins::Pins, scratch: &mut [u8], job: &Job) -> Result<(), SwdFlashError> {
    let clock = Cell::new(pins::half_cycles(CLOCK_HZ));
    let mut dap = pins.session(&clock);
    let (request, response) = scratch.split_at_mut(SCRATCH_LEN / 2);
    let mut link = Local::new(&mut dap, request, response);
    let result = flash(&mut link, job).await;
    link.disconnect();
    result
}

async fn flash(link: &mut Local<'_, '_>, job: &Job) -> Result<(), SwdFlashError> {
    link.connect()?;
    reset_and_halt(link).await?;
    let image = &job.image[..job.length as usize];
    let end = job.address + job.length;

    // Unlock and clear stale errors.
    if link.read32(FLASH_CR)? & CR_LOCK != 0 {
        link.write32(FLASH_KEYR, 0x4567_0123)?;
        link.write32(FLASH_KEYR, 0xcdef_89ab)?;
    }
    link.write32(FLASH_SR, SR_ERRORS | 1)?;

    let first = SECTORS.iter().rposition(|&s| s <= job.address).unwrap_or(0);
    let last = SECTORS
        .iter()
        .position(|&s| s >= end)
        .unwrap_or(SECTORS.len() - 1);
    let count = (last - first) as u8;
    for (index, sector) in (first..last).enumerate() {
        set_status(SwdFlashStatus::Erasing {
            index: index as u8,
            count,
        });
        link.write32(FLASH_CR, CR_PSIZE_X32 | CR_SER | ((sector as u32) << 3))?;
        link.write32(
            FLASH_CR,
            CR_PSIZE_X32 | CR_SER | ((sector as u32) << 3) | CR_STRT,
        )?;
        wait_idle(link, Duration::from_secs(4)).await?;
    }

    link.write32(FLASH_CR, CR_PSIZE_X32 | CR_PG)?;
    let block = BLOCK_WORDS * 4;
    for (index, chunk) in image.chunks(block).enumerate() {
        let offset = index * block;
        // Erased flash already reads 0xff.
        if chunk.iter().any(|&b| b != 0xff) {
            link.write_block(job.address + offset as u32, chunk)?;
        }
        if index % 16 == 15 {
            check_errors(link)?;
            set_status(SwdFlashStatus::Programming {
                done: (offset + chunk.len()) as u32,
                length: job.length,
            });
        }
        yield_now().await;
    }
    wait_idle(link, Duration::from_millis(100)).await?;
    link.write32(FLASH_CR, CR_LOCK)?;

    let mut hash = Sha256::new();
    let mut readback = [0u8; BLOCK_WORDS * 4];
    for (index, chunk) in image.chunks(block).enumerate() {
        let offset = index * block;
        let out = &mut readback[..chunk.len()];
        link.read_block(job.address + offset as u32, out)?;
        hash.update(&*out);
        if index % 16 == 15 {
            set_status(SwdFlashStatus::Verifying {
                done: (offset + chunk.len()) as u32,
                length: job.length,
            });
        }
        yield_now().await;
    }
    if Digest::from(hash.finalize()) != job.digest {
        return Err(SwdFlashError::Verify);
    }

    // Run the new image from reset, without the debugger's catch.
    let demcr = link.read32(DEMCR)?;
    link.write32(DEMCR, demcr & !VC_CORERESET)?;
    link.write32(DHCSR, DBGKEY)?;
    let _ = link.write32(AIRCR, SYSRESETREQ);
    Ok(())
}

/// Reset the controller into a halt at its reset vector: the firmware stops
/// and its peripherals (the gate PWM included) return to reset state.
async fn reset_and_halt(link: &mut Local<'_, '_>) -> Result<(), SwdFlashError> {
    link.write32(DHCSR, DBGKEY | C_DEBUGEN | C_HALT)?;
    let demcr = link.read32(DEMCR)?;
    link.write32(DEMCR, demcr | VC_CORERESET)?;
    // The reply can be lost as the system resets.
    let _ = link.write32(AIRCR, SYSRESETREQ);
    let deadline = Instant::now() + Duration::from_millis(500);
    loop {
        Timer::after_millis(5).await;
        match link.read32(DHCSR) {
            Ok(dhcsr) if dhcsr & S_HALT != 0 => return Ok(()),
            Ok(_) => {}
            Err(_) => link.clear_errors(),
        }
        if Instant::now() > deadline {
            return Err(SwdFlashError::Timeout);
        }
    }
}

fn check_errors(link: &mut Local<'_, '_>) -> Result<(), SwdFlashError> {
    let status = link.read32(FLASH_SR)?;
    if status & SR_ERRORS != 0 {
        return Err(SwdFlashError::Flash { status });
    }
    Ok(())
}

async fn wait_idle(link: &mut Local<'_, '_>, limit: Duration) -> Result<(), SwdFlashError> {
    let deadline = Instant::now() + limit;
    loop {
        let status = link.read32(FLASH_SR)?;
        if status & SR_ERRORS != 0 {
            return Err(SwdFlashError::Flash { status });
        }
        if status & SR_BSY == 0 {
            return Ok(());
        }
        if Instant::now() > deadline {
            return Err(SwdFlashError::Timeout);
        }
        Timer::after_millis(2).await;
    }
}
