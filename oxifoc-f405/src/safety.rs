//! Last-resort safety: gate kill on panic/HardFault and the independent
//! watchdog.
//!
//! Replaces `panic_probe`: a panic must not leave TIM1 commutating with
//! the last duty cycles, so the handlers below clear BDTR.MOE and drop
//! the DRV8301 EN_GATE pin before any reporting.
//!
//! The IWDG covers what a panic handler can't: hard lockups and a wedged
//! FOC ISR. The ADC ISR feeds the dog every PWM cycle; if it stops, the
//! chip resets and reboots with PWM outputs disabled and EN_GATE low.

use embassy_stm32::{Peri, pac, peripherals, wdg::IndependentWatchdog};

/// Watchdog timeout. Must outlive the longest CPU stall with no ISR
/// running: the storage region sits in sectors 10-11, which are 128 KB
/// sectors — a blocking erase stalls the core (code executes from the
/// same flash) for 1 s TYPICAL, up to 2 s at temperature/voltage corners
/// (RM0090/F405 datasheet). The old 1 s value was derived from the 16 KB
/// sector figure and reset the chip mid config-save at spec-typical
/// erase times. Config writes are Busy-gated, so the motor is stopped
/// for the whole stall either way.
const IWDG_TIMEOUT_US: u32 = 3_000_000;

/// Drop all gate outputs at the register level. No ownership of TIM1 or
/// the GPIO needed — callable from panic/fault context.
pub fn kill_gates() {
    // MOE=0 puts every TIM1 output into its inactive state immediately.
    pac::TIM1.bdtr().modify(|w| w.set_moe(false));
    // EN_GATE (PB5) low: shut down the DRV8301 gate driver entirely.
    pac::GPIOB.bsrr().write(|w| w.set_br(5, true));
}

/// Float the bridge while a debugger has the core halted. With the TIM1
/// counter stopped in debug the timer disables its outputs as if MOE were
/// cleared (RM0090, TIM1 "Debug mode"), the state `kill_gates` relies on;
/// they come back when the core runs again, and the deadman judges the
/// gap. Without it a halt leaves the last duty on the phases with no
/// current loop. The register sits in the debug domain and survives a
/// system reset; write it every boot anyway.
pub fn disable_gates_when_halted() {
    pac::DBGMCU.apb2fzr().modify(|w| w.set_tim1(true));
}

/// Read why the MCU last reset and clear the flags, so the next boot sees
/// only its own cause. Call once, first thing at boot.
pub fn take_reset_flags() -> oxifoc_core::types::diag::ResetFlags {
    let csr = pac::RCC.csr().read();
    pac::RCC.csr().modify(|w| w.set_rmvf(true));
    oxifoc_core::types::diag::ResetFlags {
        power_on: csr.porrstf(),
        brown_out: csr.borrstf(),
        pin: csr.pinrstf(),
        software: csr.sftrstf(),
        independent_watchdog: csr.iwdgrstf(),
        window_watchdog: csr.wwdgrstf(),
        low_power: csr.lpwrrstf(),
    }
}

/// Configure and start the IWDG. Call only once the FOC ISR is running —
/// it is the sole feeder.
pub fn arm_watchdog(iwdg: Peri<'static, peripherals::IWDG>) {
    // Stop the IWDG while a debugger has the core halted, otherwise
    // every breakpoint ends in a watchdog reset.
    pac::DBGMCU.apb1fzr().modify(|w| w.set_iwdg(true));
    let mut wdg = IndependentWatchdog::new(iwdg, IWDG_TIMEOUT_US);
    wdg.unleash();
}

/// Feed the watchdog. Raw register write so the ISR doesn't need to own
/// the peripheral. A no-op until [`arm_watchdog`] runs.
#[inline]
pub fn feed_watchdog() {
    pac::IWDG
        .kr()
        .write(|w| w.set_key(pac::iwdg::vals::Key::Reset));
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    kill_gates();
    crate::crash::record_panic(info);
    crate::logging::enter_fatal();
    defmt::error!("PANIC: {}", defmt::Display2Format(info));
    // Same exit as panic-probe: UDF halts the core under a debugger
    // (vector catch); standalone it escalates to lockup and the IWDG
    // resets the board.
    cortex_m::asm::udf();
}

#[cortex_m_rt::exception]
unsafe fn HardFault(frame: &cortex_m_rt::ExceptionFrame) -> ! {
    kill_gates();
    crate::crash::record_hard_fault(frame);
    crate::logging::enter_fatal();
    defmt::error!(
        "HARD FAULT: pc={=u32:#x} lr={=u32:#x}",
        frame.pc(),
        frame.lr()
    );
    // Under a debugger the vector catch halted us before this handler
    // ran; standalone, spin until the IWDG resets the board.
    loop {
        core::hint::spin_loop();
    }
}
