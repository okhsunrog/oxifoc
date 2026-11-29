//! ESP HAL adapter for dap-rs's GPIO bit-banger.

use core::sync::atomic::{AtomicU32, Ordering};

use dap_rs::{
    dap::{Dap, DapLeds, DelayNs, HostStatus},
    driver::bitbang::{BitbangAdapter, DelayCycles, InputOutputPin, JtagAdapter, SwdAdapter},
    swo::NoSwo,
};
use esp_hal::{
    clock,
    delay::Delay,
    gpio::{AnyPin, Flex, InputConfig, OutputConfig, Pin},
    peripherals::GPIO,
};
use riscv::register::mcycle;

use super::{framing::PACKET_SIZE, packet::DEFAULT_CLOCK_HZ};

/// The two probe pins. `Flex` configures them once as GPIOs; the bit-banger
/// then drives them through the GPIO set, clear and input registers, which
/// take a few cycles where a HAL call took dozens.
pub struct Pins {
    clk: Flex<'static>,
    /// Held so the pin stays configured as a GPIO; driven by `dio_mask`.
    _dio: Flex<'static>,
    clk_mask: u32,
    dio_mask: u32,
}

impl Pins {
    pub fn new(clk: AnyPin<'static>, dio: AnyPin<'static>) -> Self {
        // Both probe pins sit in the first GPIO bank (GPIO4 and GPIO5).
        let clk_mask = 1 << clk.number();
        let dio_mask = 1 << dio.number();
        let mut clk = Flex::new(clk);
        let mut dio = Flex::new(dio);
        for pin in [&mut clk, &mut dio] {
            pin.set_output_enable(false);
            pin.apply_input_config(&InputConfig::default());
            pin.apply_output_config(&OutputConfig::default());
            pin.set_input_enable(true);
        }
        clk.set_low();
        Self {
            clk,
            _dio: dio,
            clk_mask,
            dio_mask,
        }
    }

    /// A bit-banger on these pins at the default clock. It drives them by
    /// their masks and keeps no borrow: whoever holds `&mut Pins` (the
    /// probe's pin lock) owns the session too.
    pub fn session(&mut self) -> Session {
        // SWCLK idles low until the client starts the SWD link.
        self.clk.set_low();
        set_clock(DEFAULT_CLOCK_HZ);
        let adapter = BitbangAdapter::new(
            IoPin::NONE, // NRST is unavailable. Use the target's SYSRESETREQ.
            IoPin::NONE,
            IoPin::new(self.dio_mask),
            IoPin::new(self.clk_mask),
            IoPin::NONE,
            SckDelay::new(),
            &mut [],
        );
        Dap::new(adapter, NoLeds, Delay::new(), NoSwo, "2.1.0", PACKET_SIZE)
    }
}

pub type Session = Dap<
    'static,
    BitbangAdapter<IoPin, SckDelay>,
    NoLeds,
    Delay,
    JtagAdapter<IoPin, SckDelay>,
    SwdAdapter<IoPin, SckDelay>,
    NoSwo,
>;

/// One pin of the bit-banger by its GPIO mask, or none (`mask` 0) for the
/// lines this board does not wire.
pub struct IoPin {
    mask: u32,
}

impl IoPin {
    const NONE: Self = Self { mask: 0 };

    fn new(mask: u32) -> Self {
        Self { mask }
    }
}

impl InputOutputPin for IoPin {
    #[inline(always)]
    fn set_as_output(&mut self) {
        if self.mask != 0 {
            // SAFETY: a set register: only this pin's bit is written.
            GPIO::regs()
                .enable_w1ts()
                .write(|w| unsafe { w.bits(self.mask) });
        }
    }

    #[inline(always)]
    fn set_high(&mut self, high: bool) {
        if self.mask == 0 {
            return;
        }
        let gpio = GPIO::regs();
        if high {
            // SAFETY: a set register: only this pin's bit is written.
            gpio.out_w1ts().write(|w| unsafe { w.bits(self.mask) });
        } else {
            // SAFETY: a clear register: only this pin's bit is written.
            gpio.out_w1tc().write(|w| unsafe { w.bits(self.mask) });
        }
    }

    #[inline(always)]
    fn set_as_input(&mut self) {
        if self.mask != 0 {
            // SAFETY: a clear register: only this pin's bit is written.
            GPIO::regs()
                .enable_w1tc()
                .write(|w| unsafe { w.bits(self.mask) });
        }
    }

    #[inline(always)]
    fn is_high(&mut self) -> bool {
        self.mask == 0 || GPIO::regs().in_().read().bits() & self.mask != 0
    }
}

impl Drop for IoPin {
    fn drop(&mut self) {
        // A dropped TCP future releases the bus even without DAP_Disconnect.
        self.set_as_input();
    }
}

/// Half-period timing against deadlines: each wait ends half a period after
/// the previous one ended, so the pin accesses and the adapter's own work
/// between two waits come out of the half-period instead of adding to it.
/// A wait that finds its deadline passed (an interrupt, a slow stretch)
/// starts the count again from now.
pub struct SckDelay {
    deadline: u32,
}

impl SckDelay {
    fn new() -> Self {
        Self {
            deadline: mcycle::read() as u32,
        }
    }
}

/// CPU cycles per SWCLK half-period, for whichever session holds the pins.
static HALF_CYCLES: AtomicU32 = AtomicU32::new(120);

/// Set SWCLK for the next edge (DAP_SWJ_Clock, or the flasher's rate).
pub fn set_clock(hz: u32) {
    HALF_CYCLES.store(half_cycles(hz), Ordering::Relaxed);
}

fn half_cycles(hz: u32) -> u32 {
    clock::cpu_clock().as_hz().div_ceil(2 * hz)
}

impl DelayNs for SckDelay {
    fn delay_ns(&mut self, ns: u32) {
        Delay::new().delay_ns(ns);
    }
}

impl DelayCycles for SckDelay {
    fn cpu_clock(&self) -> u32 {
        clock::cpu_clock().as_hz()
    }

    #[inline(always)]
    fn delay_cycles(&mut self, _cycles: u32) {
        // Apply a DAP_SWJ_Clock change to the next edge. The generic adapter
        // updates its own delay only when it processes a sequence command.
        let target = self
            .deadline
            .wrapping_add(HALF_CYCLES.load(Ordering::Relaxed));
        let now = mcycle::read() as u32;
        if (now.wrapping_sub(target) as i32) >= 0 {
            self.deadline = now;
            return;
        }
        while ((mcycle::read() as u32).wrapping_sub(target) as i32) < 0 {
            core::hint::spin_loop();
        }
        self.deadline = target;
    }
}

pub struct NoLeds;

impl DapLeds for NoLeds {
    fn react_to_host_status(&mut self, _status: HostStatus) {}
}
