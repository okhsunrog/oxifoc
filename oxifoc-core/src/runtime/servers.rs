//! Protocol servers that access state directly
//!
//! These servers handle ergot protocol requests by accessing the global
//! state module. Platforms define their own state globals using
//! `define_platform_state!` macro.
//!
//! # Usage
//!
//! ```ignore
//! // In platform - define state globals
//! oxifoc_core::define_platform_state!(MyFault);
//!
//! // In platform - single task wrapper
//! #[embassy_executor::task]
//! pub async fn protocol_servers() {
//!     let device_info = HardwareInfo { hw, sw, ..Default::default() };
//!     oxifoc_core::runtime::run_all_servers(
//!         STACK.endpoints(),
//!         device_info,
//!         &STATE,
//!         &FAULT_REGISTRY,
//!         foc_freq_hz,
//!         control_timing,
//!         link_block_bytes,
//!     ).await
//! }
//! ```

use core::cell::RefCell;
use core::pin::pin;

use critical_section::Mutex as CriticalSectionMutex;
use embassy_futures::join::{join, join3};
use embassy_futures::select::{Either, select};

use crate::state::DriverCommand;
#[cfg(feature = "storage")]
use crate::state::model::{CONFIG_COORDINATOR, CachedConfigAck, ModelApplyGuard};
#[cfg(feature = "storage")]
use crate::state::{DriverOperation, FlashPendingGuard};
use ergot::net_stack::{NetStackHandle, endpoints::Endpoints};

use super::raw_stream::raw_session_servers;

#[cfg(feature = "storage")]
use crate::foc::config::BoardConfig;
#[cfg(feature = "storage")]
use crate::foc::controller::FocController;
#[cfg(feature = "storage")]
use crate::foc::detection::pi_tuning;
use crate::foc::fault::{FaultRegistry, PlatformFault};
#[cfg(feature = "storage")]
use crate::foc::pwm::SvpwmModulator;
#[cfg(feature = "storage")]
use crate::foc::trig::LibmSinCos;
#[cfg(feature = "storage")]
use crate::icd::{ConfigEndpoint, ConfigRequest, ConfigResponse};
use crate::icd::{
    FaultEndpoint, FaultRequest, FaultResponse, HardwareInfo, HardwareInfoEndpoint, MotorEndpoint,
    MotorRequest, MotorStatus, SlowTelemetry, SlowTelemetryEndpoint,
};
#[cfg(feature = "storage")]
use crate::motor::foc_driver::{CurrentLimits, PreparedMotorModel};
use crate::runtime::streaming::cmd_stats;
#[cfg(feature = "storage")]
use crate::state;
#[cfg(feature = "storage")]
use crate::state::model::ModelConfigUpdate;
use crate::state::{CMD_CHANNEL, MOTOR_COMMAND_DONE, MotorControlState};
#[cfg(all(feature = "delivery", feature = "detection", feature = "storage"))]
use crate::storage::InstalledDrive;
#[cfg(feature = "storage")]
use crate::storage::{CurrentLimitsConfig, MotorParamsConfig, PwmConfigLimits, PwmConfigStored};
use crate::timer::Timer;
#[cfg(feature = "storage")]
use crate::types::{ConfigGroupId, ConfigValue, ControlMode};
use crate::types::{ControlTiming, MotorCommandOutcome};
#[cfg(all(feature = "delivery", feature = "detection", feature = "storage"))]
use crate::types::{Keyed, SaveDriveSetup};

/// Bound on the ISR-confirmation wait in [`motor_command_server`]. Normal
/// confirmation is sub-millisecond (the 20 kHz ISR drains the channel every
/// cycle); the bound exists for the pathological cases — control loop not
/// started yet, or the chip stalled by an internal-flash erase (up to ~2 s on
/// an F4 128 KB sector, but Persist guarantees the motor is stopped and no
/// motor traffic is in flight then). Must stay below the host's 2 s response
/// timeout so the host receives a typed [`MotorCommandOutcome::TimedOut`]
/// instead of an unattributable transport timeout.
pub const MOTOR_ACK_TIMEOUT_MS: u64 = 1_000;
#[cfg(feature = "storage")]
use crate::storage::{FLASH_CHANNEL, FLASH_DONE, FlashOperation, RuntimeConfig};
#[cfg(feature = "storage")]
use crate::units::{ConstZero, ElectricCurrent, volts};

/// Device info server - responds to info requests from host
///
/// Returns hardware and software version information.
/// Also marks the communication link as active on first request.
pub async fn info_server<NS, const N: usize>(
    endpoints: Endpoints<NS>,
    device_info: HardwareInfo,
    state_mutex: &'static CriticalSectionMutex<RefCell<MotorControlState>>,
) where
    NS: NetStackHandle,
{
    let server = endpoints.bounded_server::<HardwareInfoEndpoint, N>(Some("hardware_info"));
    let server = pin!(server);
    let mut h = server.attach();

    loop {
        let info = device_info.clone();
        let _result = h
            .serve(|_req: &()| {
                #[cfg(feature = "defmt")]
                defmt::info!("HardwareInfo request received");
                // Mark link as active on first request
                critical_section::with(|cs| {
                    state_mutex.borrow(cs).borrow_mut().set_link_active();
                });
                async move { info }
            })
            .await;
        #[cfg(feature = "defmt")]
        defmt::info!(
            "HardwareInfo response send result: {:?}",
            defmt::Debug2Format(&_result)
        );
    }
}

/// Hall sensor server - responds to Hall sensor data requests
///
/// Motor control server - handles motor control mode changes
///
/// Sends the sequenced request to CMD_CHANNEL and responds only after the ISR
/// has applied or rejected it — or after [`MOTOR_ACK_TIMEOUT_MS`] with
/// [`MotorCommandOutcome::TimedOut`] if the ISR never confirms (control loop
/// not running yet, or stalled by a flash erase).
pub async fn motor_command_server<NS, F, T, const N: usize>(
    endpoints: Endpoints<NS>,
    state_mutex: &'static CriticalSectionMutex<RefCell<MotorControlState>>,
    fault_registry: &'static FaultRegistry<F>,
) where
    NS: NetStackHandle,
    F: PlatformFault,
    T: Timer,
{
    let server = endpoints.bounded_server::<MotorEndpoint, N>(Some("motor"));
    let server = pin!(server);
    let mut h = server.attach();

    loop {
        let result = h
            .serve(|request: &MotorRequest| {
                let request = *request;
                cmd_stats::MOTOR_REQS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
                async move {
                    let confirm = async {
                        MOTOR_COMMAND_DONE.reset();
                        CMD_CHANNEL.send(DriverCommand::Motor(request)).await;
                        loop {
                            let (session, seq, outcome) = MOTOR_COMMAND_DONE.wait().await;
                            if session == request.source_session && seq == request.seq {
                                break outcome;
                            }
                            // Completion of an earlier request that timed out
                            // server-side and was drained late (e.g. the ISR
                            // resumed after a flash-erase stall). Not ours —
                            // keep waiting for this request's confirmation
                            // instead of reporting a foreign outcome.
                        }
                    };
                    let outcome = match select(confirm, T::after_millis(MOTOR_ACK_TIMEOUT_MS)).await
                    {
                        Either::First(outcome) => outcome,
                        // Timeout also covers CMD_CHANNEL.send never
                        // completing (channel full because nothing drains
                        // it): dropping the send future un-queues us and the
                        // host gets a typed outcome instead of a transport
                        // timeout with no diagnosis.
                        Either::Second(()) => MotorCommandOutcome::TimedOut,
                    };
                    critical_section::with(|cs| {
                        let state = state_mutex.borrow(cs).borrow();
                        MotorStatus {
                            outcome,
                            state: state.motor_state,
                            mode: state.control_mode,
                            fault_count: fault_registry.count() as u8,
                        }
                    })
                }
            })
            .await;
        if result.is_err() {
            cmd_stats::MOTOR_ACK_SEND_ERRORS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        }
    }
}

/// Fault management server - handles fault queries and clear requests
///
/// Allows host to read current fault state and clear faults.
pub async fn fault_server<NS, F, const N: usize>(
    endpoints: Endpoints<NS>,
    fault_registry: &'static FaultRegistry<F>,
) where
    NS: NetStackHandle,
    F: PlatformFault,
{
    use crate::types::FaultClearTarget;

    let server = endpoints.bounded_server::<FaultEndpoint, N>(Some("fault"));
    let server = pin!(server);
    let mut h = server.attach();
    // Compact action cache: retaining only IDs is sufficient because a retry
    // returns the *current* snapshot without executing Clear again. That is
    // stronger than caching the old snapshot: a re-asserted fault is visible
    // in the retry response but cannot be accidentally cleared.
    let clear_cache_storage = CriticalSectionMutex::new(RefCell::new([None; 4]));
    let clear_cache = &clear_cache_storage;
    let clear_cache_next_storage = CriticalSectionMutex::new(RefCell::new(0usize));
    let clear_cache_next = &clear_cache_next_storage;

    loop {
        let _ = h
            .serve(|req: &FaultRequest| {
                let response = match req {
                    FaultRequest::Query => {
                        FaultResponse::Snapshot(fault_registry.snapshot_response())
                    }
                    FaultRequest::History { start } => {
                        FaultResponse::History(fault_registry.history_page(*start))
                    }
                    FaultRequest::Clear(keyed) => {
                        let duplicate = critical_section::with(|cs| {
                            clear_cache
                                .borrow(cs)
                                .borrow()
                                .iter()
                                .flatten()
                                .any(|id| *id == keyed.id)
                        });
                        if duplicate {
                            let snapshot = fault_registry.snapshot_response();
                            FaultResponse::Cleared {
                                req_id: keyed.id,
                                snapshot,
                            }
                        } else {
                            let category = match keyed.inner.target {
                                FaultClearTarget::Category(category) => Some(category),
                                FaultClearTarget::All => None,
                            };
                            if !fault_registry
                                .clear_if_generation(keyed.inner.expected_generation, category)
                            {
                                FaultResponse::Conflict(fault_registry.snapshot_response())
                            } else {
                                critical_section::with(|cs| {
                                    let mut entries = clear_cache.borrow(cs).borrow_mut();
                                    let mut next = clear_cache_next.borrow(cs).borrow_mut();
                                    entries[*next] = Some(keyed.id);
                                    *next = (*next + 1) % entries.len();
                                });
                                FaultResponse::Cleared {
                                    req_id: keyed.id,
                                    snapshot: fault_registry.snapshot_response(),
                                }
                            }
                        }
                    }
                };
                async move { response }
            })
            .await;
    }
}

/// Per-group boundary validation for config writes: every malformed write
/// fails loudly with `Invalid` instead of persisting garbage or a silent
/// no-op. (A sync helper, not match guards in the server: the float checks
/// stay out of the task's future, which flash-tight boards' flash and RAM
/// budgets ride.)
///
/// - CurrentLimits: an incoherent limits pair must fail loudly — the
///   builder would clamp it silently, and the user has to learn the
///   headroom rule, not wonder why full throttle is weak
///   (notes/fault-overhaul.md §4).
/// - Derating: a malformed ramp would silently fall back to the default
///   config in the runtime decoder.
/// - DcOffsets: raw ADC counts — finite and within the converter range.
/// - PiGains: NaN/zero/negative gains used to persist with `Ok`, get
///   silently dropped by the live-apply sanity gate (masking the bad write
///   for the session), then apply VERBATIM at the next boot — NaN vd/vq
///   with the dq overcurrent check comparing false.
/// - MotorParams: an invalid write used to return `Ok` while both
///   live-apply and boot ignored it.
/// - HallCalibration: only physical states 1-6 may be marked valid and their
///   angles must be finite; otherwise Hall commutation can ingest NaN or boot
///   with an incomplete table.
/// - VoltageLimits: ordered, positive; the ISR also verifies board bounds.
/// - PwmConfig: boards that consume this group at boot supply their limits.
#[cfg(feature = "storage")]
fn write_is_acceptable(w: &ConfigValue, pwm_limits: Option<PwmConfigLimits>) -> bool {
    use crate::types::ConfigValue;
    let counts_ok = |v: f32| (0.0..=f32::from(u16::MAX)).contains(&v);
    match w {
        ConfigValue::BoardCalibration(v) => v.is_sane(),
        ConfigValue::CurrentLimits(v) => v.is_coherent(),
        ConfigValue::Derating(v) => v.is_sane(),
        ConfigValue::Drive(_) => true,
        ConfigValue::MotorFeedback(v) => v.is_sane(),
        ConfigValue::DcOffsets(v) => {
            counts_ok(v.phase_a) && counts_ok(v.phase_b) && counts_ok(v.phase_c)
        }
        ConfigValue::PiGains(v) => v.is_sane(),
        ConfigValue::VoltageFeedforward(_) | ConfigValue::MotorTemperature(_) => true,
        ConfigValue::MotorParams(v) => v.is_valid(),
        ConfigValue::HallCalibration(v) => v.is_calibrated(),
        ConfigValue::HallTuning(v) => v.is_sane(),
        ConfigValue::VoltageLimits(value) => value.is_sane(),
        ConfigValue::PwmConfig(config) => pwm_limits.is_some_and(|limits| limits.accepts(config)),
        ConfigValue::Failsafe(v) => v.is_sane(),
        ConfigValue::Velocity(v) => v.is_sane(),
    }
}

#[cfg(feature = "storage")]
fn write_is_live_safe_while_running(w: &ConfigValue) -> bool {
    use crate::types::ConfigValue;
    matches!(
        w,
        ConfigValue::CurrentLimits(_) | ConfigValue::Failsafe(_) | ConfigValue::Velocity(_)
    )
}

#[cfg(feature = "storage")]
/// Which stored records a config request replaces when it succeeds; a
/// replaced record is no longer corrupt (`RuntimeConfig::mark_rewritten`).
#[cfg(feature = "storage")]
enum RecordRewrite {
    None,
    Group(ConfigGroupId),
    DriveSetup,
    All,
}

#[cfg(feature = "storage")]
impl RecordRewrite {
    fn of(req: &ConfigRequest) -> Self {
        match req {
            ConfigRequest::Apply(keyed) => Self::Group(keyed.inner.write.group()),
            ConfigRequest::Persist(keyed) => Self::Group(keyed.inner.group),
            ConfigRequest::SaveDriveSetup(_) => Self::DriveSetup,
            ConfigRequest::ResetAll(_) => Self::All,
            ConfigRequest::Read(_) => Self::None,
        }
    }

    /// After a successful write, clear the replaced groups and refresh the
    /// start interlock and warning mirrored in the motor state.
    fn commit(
        self,
        response: &ConfigResponse,
        runtime_config: &CriticalSectionMutex<RefCell<RuntimeConfig>>,
        state_mutex: &CriticalSectionMutex<RefCell<MotorControlState>>,
    ) {
        let succeeded = match self {
            Self::None => return,
            Self::Group(_) => matches!(
                response,
                ConfigResponse::Applied { .. }
                    | ConfigResponse::Staged { .. }
                    | ConfigResponse::Persisted { .. }
            ),
            Self::DriveSetup => matches!(response, ConfigResponse::Persisted { .. }),
            // A reset installs `RuntimeConfig::default()`, which has no
            // corrupt records; only the mirror needs refreshing.
            Self::All => matches!(response, ConfigResponse::Reset),
        };
        if !succeeded {
            return;
        }
        critical_section::with(|cs| {
            let mut cfg = runtime_config.borrow(cs).borrow_mut();
            match self {
                Self::Group(group) => cfg.mark_rewritten(group),
                Self::DriveSetup => ConfigGroupId::ALL
                    .into_iter()
                    .filter(|group| group.is_setup_component())
                    .for_each(|group| cfg.mark_rewritten(group)),
                Self::None | Self::All => {}
            }
            state_mutex.borrow(cs).borrow_mut().load_record_health(&cfg);
        });
    }
}

fn config_value(cfg: &RuntimeConfig, group: ConfigGroupId) -> Option<ConfigValue> {
    use crate::types::{ConfigGroupId as G, ConfigValue as V};
    match group {
        G::BoardCalibration => cfg.board_calibration.map(V::BoardCalibration),
        G::MotorParams => cfg.motor_params.clone().map(V::MotorParams),
        G::HallCalibration => cfg.hall_calibration.map(V::HallCalibration),
        G::DcOffsets => cfg.dc_offsets.clone().map(V::DcOffsets),
        G::CurrentLimits => cfg.current_limits.clone().map(V::CurrentLimits),
        G::VoltageLimits => cfg.voltage_limits.clone().map(V::VoltageLimits),
        G::PwmConfig => cfg.pwm_config.clone().map(V::PwmConfig),
        G::PiGains => cfg.pi_gains.clone().map(V::PiGains),
        G::HallTuning => cfg.hall_tuning.clone().map(V::HallTuning),
        G::Failsafe => cfg.failsafe.clone().map(V::Failsafe),
        G::Velocity => cfg.velocity.map(V::Velocity),
        G::Derating => cfg.derating.map(V::Derating),
        G::VoltageFeedforward => cfg.voltage_feedforward.map(V::VoltageFeedforward),
        G::MotorTemperature => cfg.motor_temperature.map(V::MotorTemperature),
        G::Drive => cfg.drive.map(V::Drive),
        G::MotorFeedback => cfg.motor_feedback.map(V::MotorFeedback),
    }
}

#[cfg(feature = "storage")]
fn resolved_config(
    cfg: &RuntimeConfig,
    group: ConfigGroupId,
    board: &BoardConfig,
) -> Option<ConfigValue> {
    use crate::storage::{CurrentLimitsConfig, PiGainsConfig, VoltageLimitsConfig};
    use crate::types::{ConfigGroupId, ConfigValue};
    match group {
        ConfigGroupId::MotorParams => cfg.motor_params.clone().map(|mut motor| {
            motor.max_current = Some(motor.rating_current().unwrap_or(ElectricCurrent::ZERO));
            ConfigValue::MotorParams(motor)
        }),
        ConfigGroupId::VoltageLimits => Some(ConfigValue::VoltageLimits(
            cfg.voltage_limits.clone().unwrap_or(VoltageLimitsConfig {
                min_vbus_mv: board.min_vbus_mv,
                max_vbus_mv: board.max_vbus_mv,
            }),
        )),
        ConfigGroupId::CurrentLimits => {
            let rating = cfg
                .motor_params
                .as_ref()
                .and_then(MotorParamsConfig::rating_current)
                .unwrap_or(ElectricCurrent::ZERO);
            let limits = CurrentLimits::from_stored(
                cfg.current_limits.as_ref(),
                board.max_phase_current,
                Some(rating),
            );
            Some(ConfigValue::CurrentLimits(CurrentLimitsConfig {
                max_iq: limits.max_current(),
                max_brake: limits.max_brake(),
                max_phase_current: limits.overcurrent_threshold(),
                bus_in_max: limits.bus_in_max(),
                bus_regen_max: limits.bus_regen_max(),
                max_dissipation: limits.max_dissipation(),
            }))
        }
        ConfigGroupId::PiGains => {
            let controller =
                FocController::<SvpwmModulator, LibmSinCos>::from_runtime_config(cfg, volts(24.0));
            let (kp, ki) = controller.id_pi.gains();
            Some(ConfigValue::PiGains(PiGainsConfig {
                kp,
                ki,
                bandwidth: cfg
                    .pi_gains
                    .as_ref()
                    .filter(|v| v.is_sane())
                    .map_or(pi_tuning::DEFAULT_BANDWIDTH, |v| v.bandwidth),
            }))
        }
        _ => None,
    }
}

/// Configuration server - handles config read/write/reset requests
///
/// Reads return the configured value, its optimistic-concurrency revision, and
/// whether flash contains that exact revision. Writes are deliberately split:
///
/// * `Apply` validates and installs live settings before acknowledging. PWM
///   is staged for the next boot. Groups whose driver update is known to be live-safe may
///   be applied while running; structural/calibration groups remain stop-only.
/// * `Persist` writes one explicitly named live revision through
///   `FLASH_CHANNEL`. It is always stop-only because internal-flash erase can
///   stall a single-bank MCU long enough to starve the FOC ISR. A concurrent
///   Apply causes `Conflict`, never persistence of an unintended newer value.
/// * baked-config firmware returns `Unsupported` for `Persist`; the volatile
///   Apply remains useful for bench tuning and `config dump --rust` extraction.
///
/// Apply/Persist carry independent request IDs. The small response cache makes
/// host retries effectively-once within the cache window and rejects reused IDs with different requests.
///
/// The board profile supplies the physical limits used to resolve effective values.
#[cfg(feature = "storage")]
#[allow(clippy::too_many_arguments)]
pub async fn config_server<NS, T: Timer, const N: usize>(
    endpoints: Endpoints<NS>,
    runtime_config: &'static CriticalSectionMutex<RefCell<RuntimeConfig>>,
    state_mutex: &'static CriticalSectionMutex<RefCell<MotorControlState>>,
    board: &BoardConfig,
    boot_epoch: u64,
    drive_pwm_hz: u32,
    persist: bool,
    pwm_limits: Option<PwmConfigLimits>,
) where
    NS: NetStackHandle,
{
    let hw_max_current = board.max_phase_current;
    use crate::icd::ConfigGroupId;
    use crate::types::{ConfigSnapshot, ConfigValue, MotorState};

    let server = endpoints.bounded_server::<ConfigEndpoint, N>(Some("config"));
    let server = pin!(server);
    let mut h = server.attach();
    let revisions = &CONFIG_COORDINATOR.revisions;
    let persisted_revisions = &CONFIG_COORDINATOR.persisted;
    if persist {
        critical_section::with(|cs| {
            let cfg = runtime_config.borrow(cs).borrow();
            let revisions = revisions.borrow(cs).borrow();
            let mut saved = persisted_revisions.borrow(cs).borrow_mut();
            for group in ConfigGroupId::ALL {
                let index = group.index();
                if revisions[index] == 0 && config_value(&cfg, group).is_some() {
                    saved[index] = Some(0);
                }
            }
        });
    }
    let action_cache = &CONFIG_COORDINATOR.actions;
    let reset_ack = CriticalSectionMutex::new(core::cell::Cell::new(None));
    let reset_ack = &reset_ack;

    #[cfg(all(feature = "detection", feature = "delivery"))]
    let setup_ack = CriticalSectionMutex::new(RefCell::new(
        None::<(Keyed<SaveDriveSetup>, ConfigResponse)>,
    ));
    #[cfg(all(feature = "detection", feature = "delivery"))]
    let setup_ack = &setup_ack;

    loop {
        let _ = h
            .serve(|req: &ConfigRequest| {
                let req = req.clone();
                let rewrites = RecordRewrite::of(&req);
                async move {
                    let response = async move {
                        let (motor_running, maintenance_busy) = critical_section::with(|cs| {
                            let state = state_mutex.borrow(cs).borrow();
                            (
                                state.motor_state == MotorState::Running,
                                state.driver_operation != DriverOperation::Idle
                                    || state::boot_current_offset_pending()
                                    || state::current_offset_request_pending()
                                    || state::model_apply_pending(),
                            )
                        });
                        let versioned = match &req {
                            ConfigRequest::Apply(keyed) => {
                                Some((keyed.inner.boot_epoch, keyed.inner.write.group()))
                            }
                            ConfigRequest::Persist(keyed) => {
                                Some((keyed.inner.boot_epoch, keyed.inner.group))
                            }
                            _ => None,
                        };
                        if let Some((epoch, group)) = versioned
                            && epoch != boot_epoch
                        {
                            let current_revision = critical_section::with(|cs| {
                                revisions.borrow(cs).borrow()[group.index()]
                            });
                            return ConfigResponse::Conflict { current_revision };
                        }
                        let action_id = match &req {
                            ConfigRequest::Apply(keyed) => Some(keyed.id),
                            ConfigRequest::Persist(keyed) => Some(keyed.id),
                            ConfigRequest::Read(_)
                            | ConfigRequest::ResetAll(_)
                            | ConfigRequest::SaveDriveSetup(_) => None,
                        };
                        let replay = action_id
                            .map(|id| {
                                critical_section::with(|cs| {
                                    action_cache.borrow(cs).borrow_mut().begin(id, &req)
                                })
                                .map(|ack| ack.map(|ack| (id, ack)))
                            })
                            .transpose();
                        let Ok(replay) = replay else {
                            return ConfigResponse::Invalid;
                        };
                        if let Some((id, ack)) = replay.flatten() {
                            return match ack {
                                CachedConfigAck::Applied(revision) => ConfigResponse::Applied {
                                    req_id: id,
                                    revision,
                                },
                                CachedConfigAck::Staged(revision) => ConfigResponse::Staged {
                                    req_id: id,
                                    revision,
                                },
                                CachedConfigAck::Persisted(revision) => ConfigResponse::Persisted {
                                    req_id: id,
                                    revision,
                                },
                            };
                        }
                        match req {
                            ConfigRequest::Read(group) => {
                                let (cfg, mut snapshot) = critical_section::with(|cs| {
                                    let cfg = runtime_config.borrow(cs).borrow();
                                    let revision = revisions.borrow(cs).borrow()[group.index()];
                                    let value = config_value(&cfg, group);
                                    let default = if value.is_none()
                                        && group == ConfigGroupId::CurrentLimits
                                    {
                                        Some(ConfigValue::CurrentLimits(CurrentLimitsConfig::AUTO))
                                    } else {
                                        None
                                    };
                                    let snapshot = ConfigSnapshot {
                                        group,
                                        revision,
                                        boot_epoch,
                                        valid: match group {
                                            ConfigGroupId::BoardCalibration => {
                                                cfg.board_calibration_is_valid()
                                            }
                                            ConfigGroupId::HallCalibration => {
                                                cfg.hall_calibration_is_valid()
                                            }
                                            ConfigGroupId::Drive => cfg.drive_is_valid(),
                                            ConfigGroupId::MotorFeedback => {
                                                cfg.motor_feedback_is_valid()
                                            }
                                            _ => cfg.record_is_valid(group),
                                        },
                                        persisted: persisted_revisions.borrow(cs).borrow()
                                            [group.index()]
                                            == Some(revision),
                                        value,
                                        effective: None,
                                        default,
                                    };
                                    (cfg.clone(), snapshot)
                                });
                                snapshot.effective = if group == ConfigGroupId::PwmConfig {
                                    pwm_limits.map(|limits| {
                                        ConfigValue::PwmConfig(PwmConfigStored {
                                            freq_hz: drive_pwm_hz,
                                            max_duty_percent: limits.max_duty_percent,
                                        })
                                    })
                                } else {
                                    resolved_config(&cfg, group, board)
                                };
                                ConfigResponse::Snapshot(snapshot)
                            }
                            // Boundary validation, before any persistence —
                            // the per-group rules live in `write_is_acceptable`
                            // (a sync helper: it keeps the float checks out of
                            // this task's future, which flash-tight boards'
                            // flash and RAM budgets ride).
                            ConfigRequest::Apply(ref keyed)
                                if !write_is_acceptable(&keyed.inner.write, pwm_limits) =>
                            {
                                ConfigResponse::Invalid
                            }
                            ConfigRequest::Apply(_) if maintenance_busy => ConfigResponse::Busy,
                            ConfigRequest::Apply(ref keyed)
                                if motor_running
                                    && !write_is_live_safe_while_running(&keyed.inner.write) =>
                            {
                                ConfigResponse::Busy
                            }
                            ConfigRequest::Apply(keyed) => {
                                let write = keyed.inner.write;
                                let group = write.group();
                                let current_revision = critical_section::with(|cs| {
                                    revisions.borrow(cs).borrow()[group.index()]
                                });
                                if keyed.inner.expected_revision != current_revision {
                                    return ConfigResponse::Conflict { current_revision };
                                }
                                // A measurement-source update needs no FocDriver mutation.
                                // Commit it with its mirror/revision under one CS, between
                                // complete ADC ISR executions.
                                if matches!(
                                    &write,
                                    ConfigValue::BoardCalibration(_)
                                        | ConfigValue::MotorTemperature(_)
                                ) {
                                    return critical_section::with(|cs| {
                                        let mut state = state_mutex.borrow(cs).borrow_mut();
                                        let mut cfg = runtime_config.borrow(cs).borrow_mut();
                                        match &write {
                                            ConfigValue::BoardCalibration(value) => {
                                                if !state.can_apply_board_calibration() {
                                                    return ConfigResponse::Busy;
                                                }
                                                state.board_calibration = *value;
                                                state.board_calibration_valid = true;
                                                cfg.board_calibration = Some(*value);
                                                cfg.board_calibration_invalid = false;
                                            }
                                            ConfigValue::MotorTemperature(value) => {
                                                // Permit repair after a missing expected sensor
                                                // has already raised a stop fault.
                                                if state.actuator_busy()
                                                    || state.control_mode != ControlMode::Stopped
                                                    || state::ISR_FLAGS
                                                        .detection_active
                                                        .load(core::sync::atomic::Ordering::Acquire)
                                                {
                                                    return ConfigResponse::Busy;
                                                }
                                                state::set_motor_temperature_input(*value);
                                                cfg.motor_temperature = Some(*value);
                                            }
                                            _ => unreachable!(),
                                        }
                                        let revision = current_revision.wrapping_add(1);
                                        revisions.borrow(cs).borrow_mut()[group.index()] = revision;
                                        action_cache
                                            .borrow(cs)
                                            .borrow_mut()
                                            .insert(keyed.id, CachedConfigAck::Applied(revision));
                                        ConfigResponse::Applied {
                                            req_id: keyed.id,
                                            revision,
                                        }
                                    });
                                }
                                if let ConfigValue::HallCalibration(value) = &write {
                                    let Some(guard) = ModelApplyGuard::prepare_hall(
                                        *value,
                                        runtime_config,
                                        revisions,
                                        action_cache,
                                        keyed.id,
                                        current_revision,
                                    ) else {
                                        return ConfigResponse::Busy;
                                    };
                                    return guard.apply::<T>().await;
                                }
                                if let ConfigValue::VoltageLimits(value) = &write {
                                    let Some(guard) = ModelApplyGuard::prepare_voltage_limits(
                                        value.clone(),
                                        runtime_config,
                                        &CONFIG_COORDINATOR,
                                        keyed.id,
                                        current_revision,
                                    ) else {
                                        return ConfigResponse::Busy;
                                    };
                                    return guard.apply::<T>().await;
                                }
                                if let ConfigValue::Drive(value) = &write {
                                    let Some(guard) = ModelApplyGuard::prepare_drive(
                                        *value,
                                        runtime_config,
                                        &CONFIG_COORDINATOR,
                                        keyed.id,
                                        current_revision,
                                    ) else {
                                        return ConfigResponse::Busy;
                                    };
                                    return guard.apply::<T>().await;
                                }
                                if let ConfigValue::MotorFeedback(value) = &write {
                                    let source = critical_section::with(|cs| {
                                        value.source(&runtime_config.borrow(cs).borrow())
                                    });
                                    let Some(source) = source else {
                                        return ConfigResponse::Invalid;
                                    };
                                    let Some(guard) = ModelApplyGuard::prepare_motor_feedback(
                                        *value,
                                        source,
                                        runtime_config,
                                        &CONFIG_COORDINATOR,
                                        keyed.id,
                                        current_revision,
                                    ) else {
                                        return ConfigResponse::Busy;
                                    };
                                    return guard.apply::<T>().await;
                                }
                                let model_update = match &write {
                                    ConfigValue::MotorParams(value) => {
                                        Some(ModelConfigUpdate::MotorParams(value.clone()))
                                    }
                                    ConfigValue::VoltageFeedforward(value) => {
                                        Some(ModelConfigUpdate::VoltageFeedforward(*value))
                                    }
                                    _ => None,
                                };
                                if let Some(update) = model_update {
                                    let mut config = critical_section::with(|cs| {
                                        runtime_config.borrow(cs).borrow().clone()
                                    });
                                    update.apply_to_config(&mut config);
                                    if config
                                        .motor_feedback
                                        .is_some_and(|v| v.source(&config).is_none())
                                    {
                                        return ConfigResponse::Invalid;
                                    }
                                    let vbus = critical_section::with(|cs| {
                                        state_mutex.borrow(cs).borrow().last_adc.vbus()
                                    });
                                    let model = PreparedMotorModel::from_config(
                                        &config,
                                        vbus,
                                        hw_max_current,
                                    );
                                    let Some(guard) = ModelApplyGuard::prepare(
                                        model,
                                        update,
                                        runtime_config,
                                        revisions,
                                        action_cache,
                                        keyed.id,
                                        current_revision,
                                    ) else {
                                        return ConfigResponse::Busy;
                                    };
                                    return guard.apply::<T>().await;
                                }
                                use crate::state::model::TuningUpdate;
                                let tuning = match write {
                                    ConfigValue::CurrentLimits(v) => {
                                        Some(TuningUpdate::CurrentLimits(v))
                                    }
                                    ConfigValue::PiGains(v) => Some(TuningUpdate::PiGains(v)),
                                    ConfigValue::DcOffsets(v) => Some(TuningUpdate::DcOffsets(v)),
                                    ConfigValue::Failsafe(v) => Some(TuningUpdate::Failsafe(v)),
                                    ConfigValue::Velocity(v) => Some(TuningUpdate::velocity(v)),
                                    ConfigValue::Derating(v) => Some(TuningUpdate::derating(v)),
                                    ConfigValue::HallTuning(v) => Some(TuningUpdate::HallTuning(v)),
                                    ConfigValue::PwmConfig(v) => {
                                        critical_section::with(|cs| {
                                            runtime_config.borrow(cs).borrow_mut().pwm_config =
                                                Some(v);
                                        });
                                        None
                                    }
                                    _ => unreachable!(
                                        "handled by the model or measurement input transaction"
                                    ),
                                };
                                if let Some(tuning) = tuning {
                                    let Some(guard) = ModelApplyGuard::prepare_tuning(
                                        tuning,
                                        hw_max_current,
                                        runtime_config,
                                        &CONFIG_COORDINATOR,
                                        keyed.id,
                                        current_revision,
                                    ) else {
                                        return ConfigResponse::Busy;
                                    };
                                    return guard.apply::<T>().await;
                                }
                                let revision = current_revision.wrapping_add(1);
                                critical_section::with(|cs| {
                                    revisions.borrow(cs).borrow_mut()[group.index()] = revision;
                                    action_cache
                                        .borrow(cs)
                                        .borrow_mut()
                                        .insert(keyed.id, CachedConfigAck::Staged(revision));
                                });
                                ConfigResponse::Staged {
                                    req_id: keyed.id,
                                    revision,
                                }
                            }
                            ConfigRequest::Persist(keyed) => {
                                if !persist {
                                    return ConfigResponse::Unsupported;
                                }
                                let group = keyed.inner.group;
                                if state::drive_setup_recovery_required()
                                    && group.is_setup_component()
                                {
                                    return ConfigResponse::Busy;
                                }
                                let current_revision = critical_section::with(|cs| {
                                    revisions.borrow(cs).borrow()[group.index()]
                                });
                                if keyed.inner.expected_revision != current_revision {
                                    return ConfigResponse::Conflict { current_revision };
                                }
                                let _flash_pending = FlashPendingGuard::arm();
                                if group == ConfigGroupId::BoardCalibration
                                    && !critical_section::with(|cs| {
                                        state_mutex
                                            .borrow(cs)
                                            .borrow()
                                            .can_apply_board_calibration()
                                    })
                                {
                                    return ConfigResponse::Busy;
                                }
                                let actuator_busy = critical_section::with(|cs| {
                                    state_mutex.borrow(cs).borrow().actuator_busy()
                                });
                                if actuator_busy
                                    || state::ISR_FLAGS
                                        .detection_active
                                        .load(core::sync::atomic::Ordering::Acquire)
                                {
                                    return ConfigResponse::Busy;
                                }
                                let value = critical_section::with(|cs| {
                                    let config = runtime_config.borrow(cs).borrow();
                                    if group == ConfigGroupId::HallCalibration
                                        && !config.hall_calibration_is_valid()
                                    {
                                        None
                                    } else {
                                        config_value(&config, group)
                                    }
                                });
                                let Some(value) = value else {
                                    return ConfigResponse::Invalid;
                                };
                                if let ConfigValue::PwmConfig(config) = &value
                                    && !pwm_limits.is_some_and(|limits| limits.accepts(config))
                                {
                                    return ConfigResponse::Invalid;
                                }
                                FLASH_DONE.reset();
                                if FLASH_CHANNEL.try_send(FlashOperation::Save(value)).is_err() {
                                    return ConfigResponse::Error;
                                }
                                if !FLASH_DONE.wait().await {
                                    return ConfigResponse::Error;
                                }
                                critical_section::with(|cs| {
                                    persisted_revisions.borrow(cs).borrow_mut()[group.index()] =
                                        Some(current_revision);
                                    action_cache.borrow(cs).borrow_mut().insert(
                                        keyed.id,
                                        CachedConfigAck::Persisted(current_revision),
                                    );
                                });
                                ConfigResponse::Persisted {
                                    req_id: keyed.id,
                                    revision: current_revision,
                                }
                            }
                            #[cfg(not(all(feature = "detection", feature = "delivery")))]
                            ConfigRequest::SaveDriveSetup(_) => ConfigResponse::Unsupported,
                            #[cfg(all(feature = "detection", feature = "delivery"))]
                            ConfigRequest::SaveDriveSetup(request) => {
                                let replay = critical_section::with(|cs| {
                                    let cache = setup_ack.borrow(cs).borrow();
                                    cache
                                        .as_ref()
                                        .filter(|(saved, _)| saved.id == request.id)
                                        .map(|(saved, reply)| {
                                            if saved == &request {
                                                reply.clone()
                                            } else {
                                                ConfigResponse::Invalid
                                            }
                                        })
                                });
                                if let Some(reply) = replay {
                                    return reply;
                                }
                                let reply = save_drive_setup::<T>(
                                    &request,
                                    runtime_config,
                                    state_mutex,
                                    hw_max_current,
                                    persist,
                                )
                                .await;
                                if matches!(
                                    reply,
                                    ConfigResponse::Persisted { .. }
                                        | ConfigResponse::SetupRequiresRestart { .. }
                                        | ConfigResponse::Error
                                ) {
                                    critical_section::with(|cs| {
                                        *setup_ack.borrow(cs).borrow_mut() =
                                            Some((request, reply.clone()));
                                    });
                                }
                                reply
                            }
                            ConfigRequest::ResetAll(request) => {
                                if request.inner != boot_epoch {
                                    return ConfigResponse::Conflict {
                                        current_revision: critical_section::with(|cs| {
                                            revisions.borrow(cs).borrow()
                                                [ConfigGroupId::MotorParams.index()]
                                        }),
                                    };
                                }
                                match critical_section::with(|cs| reset_ack.borrow(cs).get()) {
                                    Some((id, true)) if id == request.id => {
                                        return ConfigResponse::Reset;
                                    }
                                    Some((id, false)) if id == request.id => {
                                        return ConfigResponse::ResetRequiresRestart;
                                    }
                                    _ => {}
                                }
                                if motor_running || maintenance_busy {
                                    return ConfigResponse::Busy;
                                }
                                let _calibration_pending = FlashPendingGuard::arm();
                                if !critical_section::with(|cs| {
                                    state_mutex
                                        .borrow(cs)
                                        .borrow()
                                        .can_apply_board_calibration()
                                }) {
                                    return ConfigResponse::Busy;
                                }
                                let current_revision = critical_section::with(|cs| {
                                    revisions.borrow(cs).borrow()
                                        [ConfigGroupId::MotorParams.index()]
                                });
                                let config = RuntimeConfig::default();
                                let vbus = critical_section::with(|cs| {
                                    state_mutex.borrow(cs).borrow().last_adc.vbus()
                                });
                                let model =
                                    PreparedMotorModel::from_config(&config, vbus, hw_max_current);
                                let Some(guard) = ModelApplyGuard::prepare_reset(
                                    model,
                                    runtime_config,
                                    revisions,
                                    persisted_revisions,
                                    action_cache,
                                    current_revision,
                                ) else {
                                    return ConfigResponse::Busy;
                                };
                                if persist {
                                    FLASH_DONE.reset();
                                    if FLASH_CHANNEL.try_send(FlashOperation::EraseAll).is_err() {
                                        return ConfigResponse::Error;
                                    }
                                    state::set_drive_setup_recovery(true);
                                    if !FLASH_DONE.wait().await {
                                        critical_section::with(|cs| {
                                            reset_ack.borrow(cs).set(Some((request.id, false)));
                                        });
                                        return ConfigResponse::ResetRequiresRestart;
                                    }
                                }
                                drop(_calibration_pending);
                                let reply = guard.apply::<T>().await;
                                #[cfg(all(feature = "detection", feature = "delivery"))]
                                if matches!(reply, ConfigResponse::Reset) {
                                    critical_section::with(|cs| {
                                        *setup_ack.borrow(cs).borrow_mut() = None;
                                    });
                                    super::detect::invalidate_setup_candidate();
                                }
                                if matches!(reply, ConfigResponse::Reset) {
                                    critical_section::with(|cs| {
                                        reset_ack.borrow(cs).set(Some((request.id, true)));
                                    });
                                    reply
                                } else if persist {
                                    critical_section::with(|cs| {
                                        reset_ack.borrow(cs).set(Some((request.id, false)));
                                    });
                                    ConfigResponse::ResetRequiresRestart
                                } else {
                                    reply
                                }
                            }
                        }
                    }
                    .await;
                    rewrites.commit(&response, runtime_config, state_mutex);
                    response
                }
            })
            .await;
    }
}

#[cfg(all(feature = "storage", feature = "detection", feature = "delivery"))]
async fn save_drive_setup<T: Timer>(
    request: &Keyed<SaveDriveSetup>,
    runtime_config: &'static CriticalSectionMutex<RefCell<RuntimeConfig>>,
    state_mutex: &'static CriticalSectionMutex<RefCell<MotorControlState>>,
    board_trip: ElectricCurrent,
    persist: bool,
) -> ConfigResponse {
    use crate::state::ISR_FLAGS;
    use crate::types::{ConfigGroupId, ControlMode, MotorState};
    use core::sync::atomic::Ordering;
    if !persist {
        return ConfigResponse::Unsupported;
    }
    let flash_pending = FlashPendingGuard::arm();
    let stopped = critical_section::with(|cs| {
        let state = state_mutex.borrow(cs).borrow();
        state.motor_state == MotorState::Stopped
            && state.control_mode == ControlMode::Stopped
            && !state.actuator_busy()
            && state.board_calibration_valid
            && !ISR_FLAGS.detection_active.load(Ordering::Acquire)
    });
    if !stopped {
        return ConfigResponse::Busy;
    }
    if !super::detect::setup_is_current(&request.inner) {
        return ConfigResponse::Invalid;
    }
    let (mut config, revision, vbus) = critical_section::with(|cs| {
        (
            runtime_config.borrow(cs).borrow().clone(),
            CONFIG_COORDINATOR.revisions.borrow(cs).borrow()[ConfigGroupId::MotorParams.index()],
            state_mutex.borrow(cs).borrow().last_adc.vbus(),
        )
    });
    let trip = config
        .current_limits
        .as_ref()
        .and_then(|limits| limits.max_phase_current);
    let Ok(setup) = request.inner.setup.clone().validate(board_trip, trip) else {
        return ConfigResponse::Invalid;
    };
    let record = InstalledDrive::new(&setup);
    setup.project(&mut config);
    let mut model = PreparedMotorModel::from_config(&config, vbus, board_trip);
    if model.prepare_setup_feedback(setup.hall()).is_none() {
        return ConfigResponse::Invalid;
    }
    let Some(guard) = ModelApplyGuard::prepare(
        model,
        ModelConfigUpdate::DriveSetup(setup),
        runtime_config,
        &CONFIG_COORDINATOR.revisions,
        &CONFIG_COORDINATOR.actions,
        request.id,
        revision,
    ) else {
        return ConfigResponse::Busy;
    };
    FLASH_DONE.reset();
    if FLASH_CHANNEL
        .try_send(FlashOperation::SaveInstalledDrive(record))
        .is_err()
    {
        return ConfigResponse::Error;
    }
    // Once a write is queued, an error may leave a complete new record.
    // Inhibit starts until the prepared model is installed or reboot loads it.
    state::set_drive_setup_recovery(true);
    if !FLASH_DONE.wait().await {
        return ConfigResponse::Error;
    }
    drop(flash_pending);
    match guard.apply::<T>().await {
        ConfigResponse::Applied { revision, .. } => ConfigResponse::Persisted {
            req_id: request.id,
            revision,
        },
        _ => ConfigResponse::SetupRequiresRestart { req_id: request.id },
    }
}

/// Slow telemetry server — responds to host poll requests
///
/// Returns current system health data (vbus, temperatures, motor state, faults).
/// Host polls this at ~10Hz, which doubles as a heartbeat for device-side
/// liveness tracking.
pub async fn slow_telemetry_server<NS, F, const N: usize>(
    endpoints: Endpoints<NS>,
    state_mutex: &'static CriticalSectionMutex<RefCell<MotorControlState>>,
    fault_registry: &'static FaultRegistry<F>,
) where
    NS: NetStackHandle,
    F: PlatformFault,
{
    let server = endpoints.bounded_server::<SlowTelemetryEndpoint, N>(Some("slow_telem"));
    let server = pin!(server);
    let mut h = server.attach();
    let mut seq: u32 = 0;

    loop {
        seq = seq.wrapping_add(1);
        let current_seq = seq;

        let _ = h
            .serve(|_: &()| {
                let (vbus_mv, fet_temp, motor_temp, board_temp, motor_state, control_mode) =
                    critical_section::with(|cs| {
                        let state = state_mutex.borrow(cs).borrow();
                        (
                            state.last_adc.vbus_mv,
                            state.last_adc.fet_temp_c_x10().unwrap_or(0),
                            state.last_adc.motor_temp_c_x10(),
                            state.last_adc.board_temp_c_x10().unwrap_or(0),
                            state.motor_state,
                            state.control_mode,
                        )
                    });
                let phase_source =
                    critical_section::with(|cs| state_mutex.borrow(cs).borrow().phase_source);

                let fault_count = fault_registry.count() as u8;
                let fault_generation = fault_registry.generation();
                let (derating, velocity, iq, stop, failsafe) = critical_section::with(|cs| {
                    let state = state_mutex.borrow(cs).borrow();
                    (
                        state.derating,
                        state.last_foc.velocity,
                        state.last_foc.iq,
                        state.stop.info(),
                        state.failsafe,
                    )
                });

                async move {
                    SlowTelemetry {
                        vbus_mv,
                        fet_temp_c_x10: fet_temp,
                        motor_temp_c_x10: motor_temp,
                        board_temp_c_x10: board_temp,
                        motor_state,
                        control_mode,
                        fault_count,
                        phase_source,
                        seq: current_seq,
                        derate_drive_pct: (derating.drive * 100.0) as u8,
                        derate_brake_pct: (derating.brake * 100.0) as u8,
                        fault_generation,
                        derate_regen_pct: (derating.regen * 100.0) as u8,
                        velocity,
                        iq,
                        stop,
                        failsafe,
                    }
                }
            })
            .await;
    }
}

/// Run all protocol servers concurrently in a single task
///
/// This is the recommended way to run servers - it uses `join` to run
/// all servers concurrently within a single embassy task, which:
/// - Uses less RAM (one task allocation instead of 4)
/// - Makes it easier to share state
/// - Simplifies spawning (one task instead of many)
///
/// # Arguments
/// * `endpoints` - Ergot endpoints from the net stack
/// * `device_info` - Device information (hardware/software version)
/// * `state_mutex` - Reference to platform's STATE global
/// * `fault_registry` - Reference to platform's FAULT_REGISTRY global
///
/// # Usage
///
/// ```ignore
/// // Platform code:
/// oxifoc_core::define_platform_state!(MyFault);
///
/// #[embassy_executor::task]
/// pub async fn protocol_servers() {
///     let mut hw: String<32> = String::new();
///     let mut sw: String<32> = String::new();
///     hw.push_str("My Board").ok();
///     sw.push_str("v0.1.0").ok();
///
///     oxifoc_core::runtime::run_all_servers(
///         STACK.endpoints(),
///         HardwareInfo { hw, sw, ..Default::default() },
///         &STATE,
///         &FAULT_REGISTRY,
///         foc_freq_hz,
///         control_timing,
///         link_block_bytes,
///     ).await
/// }
/// ```
/// Run all protocol servers concurrently (without config server), including
/// the fast telemetry session servers. `link_block_bytes` is the largest raw
/// block the device's links carry in one frame
/// ([`crate::icd::raw_block_limit`] of the sink MTU).
///
/// Use [`run_all_servers_with_config`] when the `storage` feature is enabled
/// to include the configuration endpoint.
pub async fn run_all_servers<NS, F, T>(
    endpoints: Endpoints<NS>,
    device_info: HardwareInfo,
    state_mutex: &'static CriticalSectionMutex<RefCell<MotorControlState>>,
    fault_registry: &'static FaultRegistry<F>,
    foc_freq_hz: u32,
    control_timing: ControlTiming,
    link_block_bytes: usize,
) where
    NS: NetStackHandle + Clone,
    F: PlatformFault,
    T: Timer,
{
    join(
        join3(
            info_server::<NS, 2>(endpoints.clone(), device_info, state_mutex),
            motor_command_server::<NS, F, T, 2>(endpoints.clone(), state_mutex, fault_registry),
            fault_server::<NS, F, 2>(endpoints.clone(), fault_registry),
        ),
        join(
            slow_telemetry_server::<NS, F, 2>(endpoints.clone(), state_mutex, fault_registry),
            raw_session_servers::<NS, 2>(endpoints, foc_freq_hz, control_timing, link_block_bytes),
        ),
    )
    .await;
}

/// Run all protocol servers including config endpoint and the fast
/// telemetry session servers (see [`run_all_servers`]).
#[cfg(feature = "storage")]
#[allow(clippy::too_many_arguments)] // flat board-init facade; a struct would just move the names
pub async fn run_all_servers_with_config<NS, F, T>(
    endpoints: Endpoints<NS>,
    device_info: HardwareInfo,
    state_mutex: &'static CriticalSectionMutex<RefCell<MotorControlState>>,
    fault_registry: &'static FaultRegistry<F>,
    runtime_config: &'static CriticalSectionMutex<RefCell<RuntimeConfig>>,
    foc_freq_hz: u32,
    control_timing: ControlTiming,
    board: &BoardConfig,
    boot_epoch: u64,
    persist: bool,
    pwm_limits: Option<PwmConfigLimits>,
    link_block_bytes: usize,
) where
    NS: NetStackHandle + Clone,
    F: PlatformFault,
    T: Timer,
{
    let drive_pwm_hz = device_info.foc_freq_hz;
    join3(
        join3(
            info_server::<NS, 2>(endpoints.clone(), device_info, state_mutex),
            motor_command_server::<NS, F, T, 2>(endpoints.clone(), state_mutex, fault_registry),
            fault_server::<NS, F, 2>(endpoints.clone(), fault_registry),
        ),
        super::diag::diag_server::<NS, 2>(endpoints.clone(), boot_epoch),
        join3(
            slow_telemetry_server::<NS, F, 2>(endpoints.clone(), state_mutex, fault_registry),
            config_server::<NS, T, 2>(
                endpoints.clone(),
                runtime_config,
                state_mutex,
                board,
                boot_epoch,
                drive_pwm_hz,
                persist,
                pwm_limits,
            ),
            raw_session_servers::<NS, 2>(endpoints, foc_freq_hz, control_timing, link_block_bytes),
        ),
    )
    .await;
}

#[cfg(test)]
#[cfg(feature = "storage")]
mod tests {
    use super::resolved_config;
    use crate::foc::config::BoardConfig;
    use crate::storage::{CurrentLimitsConfig, RuntimeConfig};
    use crate::types::{BoardCalib, ConfigGroupId, ConfigValue, CurrentSenseTopology};
    use crate::units::{amps, ohms};

    fn board() -> BoardConfig {
        BoardConfig {
            current_sense_topology: CurrentSenseTopology::TwoShunt,
            calib: BoardCalib {
                shunt_ohms: ohms(0.0005),
                amp_gain: 20.0,
                adc_vref_mv: 3300,
                adc_max_counts: 4095,
                invert_current_sign: false,
                vbus_divider_ratio: 21.0,
            },
            max_iq_target: amps(50.0),
            max_phase_current: amps(70.0),
            max_vbus_mv: 60_000,
            min_vbus_mv: 8_000,
            max_fet_temp_c: Some(85.0),
            max_motor_temp_c: None,
            phase_sense: None,
        }
    }

    fn effective_limits(stored: CurrentLimitsConfig) -> CurrentLimitsConfig {
        let cfg = RuntimeConfig {
            current_limits: Some(stored),
            ..Default::default()
        };
        match resolved_config(&cfg, ConfigGroupId::CurrentLimits, &board()) {
            Some(ConfigValue::CurrentLimits(limits)) => limits,
            other => panic!("effective current limits missing: {other:?}"),
        }
    }

    #[test]
    fn effective_current_limits_report_unlimited_supply_as_none() {
        let unset = effective_limits(CurrentLimitsConfig::AUTO);
        assert_eq!((unset.bus_in_max, unset.bus_regen_max), (None, None));
        assert_eq!(unset.max_phase_current, Some(amps(70.0)));
        assert_eq!(unset.max_iq, Some(amps(70.0 / 1.3)));
        let lab_supply = effective_limits(CurrentLimitsConfig {
            bus_in_max: Some(amps(5.0)),
            bus_regen_max: Some(amps(0.0)),
            ..CurrentLimitsConfig::AUTO
        });
        assert_eq!(lab_supply.bus_in_max, Some(amps(5.0)));
        assert_eq!(
            lab_supply.bus_regen_max,
            Some(amps(0.0)),
            "zero regen is a real limit"
        );
    }
}
