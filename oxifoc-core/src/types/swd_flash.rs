//! Programming the controller's flash from the bridge (`cmd/swd_flash`).
//!
//! The host uploads one contiguous image into the bridge's PSRAM, chunk by
//! chunk, and asks the bridge to program it. The bridge then drives the
//! controller's SWD pins itself: it resets and halts the core, erases the
//! sectors the image covers, writes it through the AHB-AP, reads it back
//! against the digest and resets the core. No round trip to the host is on
//! that path, so it works over any of the bridge's links.

use heapless::Vec;
use postcard_schema::Schema;
use serde::{Deserialize, Serialize};

/// A chunk request fits one BLE frame with its Ergot header.
pub const CHUNK_SIZE: usize = 384;

pub type Digest = [u8; 32];

#[derive(Debug, Clone, Serialize, Deserialize, Schema)]
#[allow(
    clippy::large_enum_variant,
    reason = "bounded chunks keep the wire type allocation-free"
)]
// postcard encodes the variant index — append only.
pub enum SwdFlashRequest {
    /// Start an upload of `length` bytes to be programmed at `address`, or
    /// resume the one with the same address, length and digest.
    Begin {
        address: u32,
        length: u32,
        digest: Digest,
    },
    Chunk {
        offset: u32,
        data: Vec<u8, CHUNK_SIZE>,
    },
    /// Program the complete upload. Answers at once; poll `Status`.
    Program,
    Status,
    /// Discard the upload. Refused while programming.
    Abort,
}

// postcard encodes the variant index — append only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Schema)]
pub enum SwdFlashResponse {
    /// Bytes received in order so far.
    Received {
        offset: u32,
    },
    Status(SwdFlashStatus),
    Aborted,
    Error(SwdFlashError),
}

// postcard encodes the variant index — append only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Schema)]
pub enum SwdFlashStatus {
    Idle,
    Receiving {
        received: u32,
        length: u32,
    },
    /// Erasing the `index`th of `count` sectors.
    Erasing {
        index: u8,
        count: u8,
    },
    Programming {
        done: u32,
        length: u32,
    },
    Verifying {
        done: u32,
        length: u32,
    },
    /// Programmed, verified and reset, in `ms`.
    Done {
        ms: u32,
    },
    Failed(SwdFlashError),
}

// postcard encodes the variant index — append only.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Schema)]
pub enum SwdFlashError {
    /// This bridge has no probe pins or no memory for an image.
    Unavailable,
    /// A transfer is programming, or a wireless SWD session holds the pins.
    Busy,
    NoUpload,
    /// The image is empty, does not fit, or reaches past the flash the
    /// bridge may write (the configuration sectors are never written).
    OutOfRange,
    UnexpectedOffset,
    /// The upload does not match its digest.
    DigestMismatch,
    /// The controller did not answer on SWD (a DP or AP access failed).
    Link,
    /// The flash controller reported an error; its status register.
    Flash {
        status: u32,
    },
    /// A flash operation or the halt did not finish in time.
    Timeout,
    /// The read-back does not match the digest.
    Verify,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_chunk_fits_a_ble_frame() {
        let request = SwdFlashRequest::Chunk {
            offset: u32::MAX,
            data: Vec::from_slice(&[0xff; CHUNK_SIZE]).unwrap(),
        };
        let mut wire = [0; 481]; // 505-byte BLE MTU minus maximum Ergot header.
        assert!(postcard::to_slice(&request, &mut wire).is_ok());
    }
}
