//! Drive the controller's debug port from the bridge itself: CMSIS-DAP
//! packets built here and handed to the same dap-rs session the TCP probe
//! uses, so no request waits for a network round trip.

use super::pins::Session;

/// Words per block transfer: 512 bytes, so a block never crosses the 1 KiB
/// boundary the AP's address auto-increment is guaranteed to stay within.
pub const BLOCK_WORDS: usize = 128;

// SWD request bytes of a DAP_Transfer: APnDP (bit 0), RnW (bit 1), A[3:2].
const DP_ABORT_W: u8 = 0x00;
const DP_DPIDR_R: u8 = 0x02;
const DP_CTRL_STAT_W: u8 = 0x04;
const DP_CTRL_STAT_R: u8 = 0x06;
const DP_SELECT_W: u8 = 0x08;
const AP_CSW_W: u8 = 0x01;
const AP_CSW_R: u8 = 0x03;
const AP_TAR_W: u8 = 0x05;
const AP_DRW_W: u8 = 0x0d;
const AP_DRW_R: u8 = 0x0f;

const DAP_CONNECT: u8 = 0x02;
const DAP_DISCONNECT: u8 = 0x03;
const DAP_TRANSFER_CONFIGURE: u8 = 0x04;
const DAP_TRANSFER: u8 = 0x05;
const DAP_TRANSFER_BLOCK: u8 = 0x06;
const DAP_SWJ_SEQUENCE: u8 = 0x12;
const DAP_SWD_CONFIGURE: u8 = 0x13;
const ACK_OK: u8 = 1;

/// A DP or AP access failed, or the controller never answered.
#[derive(Debug, Clone, Copy)]
pub struct LinkError;

pub struct Local<'s, 'p> {
    dap: &'s mut Session<'p>,
    request: &'s mut [u8],
    response: &'s mut [u8],
}

impl<'s, 'p> Local<'s, 'p> {
    pub fn new(dap: &'s mut Session<'p>, request: &'s mut [u8], response: &'s mut [u8]) -> Self {
        Self {
            dap,
            request,
            response,
        }
    }

    fn run(&mut self, len: usize) -> &[u8] {
        let n = self
            .dap
            .process_command(&self.request[..len], self.response);
        &self.response[..n]
    }

    fn command(&mut self, bytes: &[u8]) -> &[u8] {
        self.request[..bytes.len()].copy_from_slice(bytes);
        self.run(bytes.len())
    }

    /// Bring up SWD and the debug and system power domains, and set the
    /// AHB-AP to 32-bit accesses with address auto-increment.
    pub fn connect(&mut self) -> Result<u32, LinkError> {
        if self.command(&[DAP_CONNECT, 1]).get(1) != Some(&1) {
            return Err(LinkError);
        }
        // Retry WAIT replies; a busy flash stalls the AHB for its write.
        self.command(&[DAP_TRANSFER_CONFIGURE, 0, 0, 1, 0, 0]);
        self.command(&[DAP_SWD_CONFIGURE, 0]);
        let ones = [0xff; 7];
        self.sequence(56, &ones);
        self.sequence(16, &[0x9e, 0xe7]); // JTAG to SWD
        self.sequence(56, &ones);
        self.sequence(8, &[0]);
        let idcode = self.read_reg(DP_DPIDR_R)?;
        self.write_reg(DP_ABORT_W, 0x1e)?;
        self.write_reg(DP_CTRL_STAT_W, 0x5000_0000)?;
        let mut powered = false;
        for _ in 0..100 {
            if self.read_reg(DP_CTRL_STAT_R)? & 0xa000_0000 == 0xa000_0000 {
                powered = true;
                break;
            }
        }
        if !powered {
            return Err(LinkError);
        }
        self.write_reg(DP_SELECT_W, 0)?;
        let csw = self.read_reg(AP_CSW_R)?;
        self.write_reg(AP_CSW_W, (csw & !0x3f) | 0x12)?;
        Ok(idcode)
    }

    /// Clear the DP's sticky errors, after an access whose reply was lost.
    pub fn clear_errors(&mut self) {
        let _ = self.write_reg(DP_ABORT_W, 0x1e);
    }

    pub fn disconnect(&mut self) {
        self.command(&[DAP_DISCONNECT]);
    }

    fn sequence(&mut self, bits: u8, data: &[u8]) {
        self.request[0] = DAP_SWJ_SEQUENCE;
        self.request[1] = bits;
        self.request[2..2 + data.len()].copy_from_slice(data);
        self.run(2 + data.len());
    }

    /// One DAP_Transfer of `ops` (request byte, write value); returns the
    /// value of the last read.
    fn transfer(&mut self, ops: &[(u8, u32)]) -> Result<u32, LinkError> {
        let mut len = 3;
        self.request[..3].copy_from_slice(&[DAP_TRANSFER, 0, ops.len() as u8]);
        for &(request, value) in ops {
            self.request[len] = request;
            len += 1;
            if request & 0x02 == 0 {
                self.request[len..len + 4].copy_from_slice(&value.to_le_bytes());
                len += 4;
            }
        }
        let count = ops.len() as u8;
        let response = self.run(len);
        if response.len() < 3 || response[1] != count || response[2] != ACK_OK {
            return Err(LinkError);
        }
        Ok(response
            .get(response.len().saturating_sub(4)..)
            .filter(|_| response.len() >= 7)
            .map_or(0, |v| u32::from_le_bytes([v[0], v[1], v[2], v[3]])))
    }

    fn read_reg(&mut self, request: u8) -> Result<u32, LinkError> {
        self.transfer(&[(request, 0)])
    }

    fn write_reg(&mut self, request: u8, value: u32) -> Result<(), LinkError> {
        self.transfer(&[(request, value)]).map(drop)
    }

    pub fn read32(&mut self, address: u32) -> Result<u32, LinkError> {
        self.transfer(&[(AP_TAR_W, address), (AP_DRW_R, 0)])
    }

    pub fn write32(&mut self, address: u32, value: u32) -> Result<(), LinkError> {
        self.transfer(&[(AP_TAR_W, address), (AP_DRW_W, value)])
            .map(drop)
    }

    /// Write up to [`BLOCK_WORDS`] words from `address`, which must not cross
    /// a 1 KiB boundary.
    pub fn write_block(&mut self, address: u32, words: &[u8]) -> Result<(), LinkError> {
        let count = words.len() / 4;
        self.write_reg(AP_TAR_W, address)?;
        self.request[..5].copy_from_slice(&[
            DAP_TRANSFER_BLOCK,
            0,
            count as u8,
            (count >> 8) as u8,
            AP_DRW_W,
        ]);
        self.request[5..5 + words.len()].copy_from_slice(words);
        let response = self.run(5 + words.len());
        block_ok(response, count)
    }

    /// Read `out.len()` bytes (a multiple of 4, at most a block) from
    /// `address`.
    pub fn read_block(&mut self, address: u32, out: &mut [u8]) -> Result<(), LinkError> {
        let count = out.len() / 4;
        self.write_reg(AP_TAR_W, address)?;
        self.request[..5].copy_from_slice(&[
            DAP_TRANSFER_BLOCK,
            0,
            count as u8,
            (count >> 8) as u8,
            AP_DRW_R,
        ]);
        let response = self.run(5);
        block_ok(response, count)?;
        let data = response.get(4..4 + out.len()).ok_or(LinkError)?;
        out.copy_from_slice(data);
        Ok(())
    }
}

fn block_ok(response: &[u8], count: usize) -> Result<(), LinkError> {
    let done = response
        .get(1..3)
        .map(|n| usize::from(u16::from_le_bytes([n[0], n[1]])));
    (done == Some(count) && response.get(3) == Some(&ACK_OK))
        .then_some(())
        .ok_or(LinkError)
}
