//! Platform-specific fault types for Simple FOCer 2 (STM32F405 + DRV8301)

use oxifoc_core::foc::fault::{FaultCategory, FaultDetail, GateDriverFlags, PlatformFault};
use oxifoc_core::foc::hall_sensor::HallFaultKind;

// Import DRV8301 fault status from driver crate
pub use drv8301_dd::FaultStatus as DrvFaultStatus;

/// F405 platform-specific faults
///
/// These faults can contain associated data from the hardware, such as
/// detailed DRV8301 fault status bits.
#[derive(Clone, Copy, PartialEq, Debug, defmt::Format)]
pub enum F405Fault {
    /// Over-current detected (from software or DRV8301)
    OverCurrent,
    /// Over-voltage on DC bus
    OverVoltage,
    /// Under-voltage on DC bus
    UnderVoltage,
    /// Over-temperature (FET)
    OverTemp,
    /// DRV8301 gate driver fault with detailed status
    DrvFault(DrvFaultStatus),
    /// DRV8301 SPI configuration failed at boot: the chip is running on its
    /// power-on defaults (shunt gain 10 instead of the calibrated 20, no
    /// VDS-OCP programmed), so every current reading and the software OC
    /// trip would be wrong. Kill class; the gate driver is held disabled.
    DrvConfigFailed,
    /// Hall sensor error (warning class: the ride continues on the
    /// fallback chain; the payload names the degradation, e.g. which wire)
    HallError(HallFaultKind),
    /// Command link stale while running (deadman / link-loss)
    CommTimeout,
    /// Graduated derating active (power rolloff > 20%) — warning class
    Derating,
    /// Stored board calibration was unreadable or invalid at boot.
    BoardCalibrationInvalid,
    /// Other stored configuration records were unreadable at boot.
    ConfigCorrupt,
    /// The observer was restarted after a non-finite state.
    ObserverNonFinite,
}

impl PlatformFault for F405Fault {
    fn category(&self) -> FaultCategory {
        match self {
            Self::OverCurrent => FaultCategory::OverCurrent,
            Self::OverVoltage => FaultCategory::OverVoltage,
            Self::UnderVoltage => FaultCategory::UnderVoltage,
            Self::OverTemp => FaultCategory::OverTemp,
            Self::DrvFault(_) => FaultCategory::DriverFault,
            Self::DrvConfigFailed => FaultCategory::DriverFault,
            Self::HallError(_) => FaultCategory::HallError,
            Self::CommTimeout => FaultCategory::CommTimeout,
            Self::Derating => FaultCategory::Derating,
            Self::BoardCalibrationInvalid => FaultCategory::CalibrationFault,
            Self::ConfigCorrupt => FaultCategory::ConfigCorrupt,
            Self::ObserverNonFinite => FaultCategory::ObserverNonFinite,
        }
    }

    fn detail(&self) -> FaultDetail {
        match self {
            Self::DrvFault(status) => FaultDetail::GateDriver {
                flags: gate_driver_flags(status),
            },
            Self::DrvConfigFailed => FaultDetail::GateDriverConfigFailed,
            Self::HallError(kind) => FaultDetail::Hall(*kind),
            _ => FaultDetail::None,
        }
    }

    // severity(): central per-category policy (FaultCategory::severity).
    // OverTemp is GracefulStop, not Kill — "must not restart while hot"
    // survives via the any_stopping() start gate (no auto-clear on OT).

    fn from_hall_kind(kind: HallFaultKind) -> Option<Self> {
        Some(Self::HallError(kind))
    }

    /// Payload-free categories the shared core protection can raise.
    // DriverFault carries the DRV status payload — raised by the
    // platform DRV handler, not through this constructor.
    fn from_category(category: FaultCategory) -> Option<Self> {
        match category {
            FaultCategory::OverCurrent => Some(Self::OverCurrent),
            FaultCategory::OverVoltage => Some(Self::OverVoltage),
            FaultCategory::UnderVoltage => Some(Self::UnderVoltage),
            FaultCategory::OverTemp => Some(Self::OverTemp),
            FaultCategory::CommTimeout => Some(Self::CommTimeout),
            FaultCategory::Derating => Some(Self::Derating),
            FaultCategory::CalibrationFault => Some(Self::BoardCalibrationInvalid),
            FaultCategory::ConfigCorrupt => Some(Self::ConfigCorrupt),
            FaultCategory::ObserverNonFinite => Some(Self::ObserverNonFinite),
            _ => None,
        }
    }
}

/// The DRV8301 status as the protocol's portable gate-driver bits.
fn gate_driver_flags(status: &DrvFaultStatus) -> u16 {
    let bit = |set: bool, flag: u16| if set { flag } else { 0 };
    let oc = GateDriverFlags::fet_overcurrent;
    bit(status.gvdd_uv, GateDriverFlags::GVDD_UNDERVOLTAGE)
        | bit(status.gvdd_ov, GateDriverFlags::GVDD_OVERVOLTAGE)
        | bit(status.pvdd_uv, GateDriverFlags::PVDD_UNDERVOLTAGE)
        | bit(status.otsd, GateDriverFlags::OVERTEMP_SHUTDOWN)
        | bit(status.otw, GateDriverFlags::OVERTEMP_WARNING)
        | bit(status.fetha_oc, oc(0, false))
        | bit(status.fetla_oc, oc(0, true))
        | bit(status.fethb_oc, oc(1, false))
        | bit(status.fetlb_oc, oc(1, true))
        | bit(status.fethc_oc, oc(2, false))
        | bit(status.fetlc_oc, oc(2, true))
}
