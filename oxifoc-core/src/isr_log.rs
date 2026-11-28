//! Log events raised in the control ISR, printed from a task.
//!
//! A defmt call in the ADC ISR costs about 1,200 cycles even with the F405's
//! deferred logger: serialization, the queue grant and waking the worker all
//! run in the interrupt. [`raise`] only stores the event's arguments and sets
//! its bit and wakes [`run`], which prints the pending events. Repeats of one
//! event between two polls print once, with the latest arguments, which also
//! keeps a per-cycle condition from flooding the log.
//!
//! Without defmt (host builds) [`raise`] prints at once: the `log` backend
//! there has no interrupt to protect.

#[cfg(all(feature = "defmt", feature = "runtime"))]
use core::sync::atomic::{AtomicU32, Ordering};

use crate::motor::foc_driver::StepError;

/// How long [`run`] collects events after a wake before printing them.
pub const POLL_MS: u64 = 10;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Event {
    FailsafeLinkLost,
    FailsafeStoppingFault,
    KillCutGate,
    StopSequenceArmed {
        policy: u8,
        terminal: u8,
        seed_iq: f32,
    },
    StepError(StepError),
    ParkBrakeReleased {
        current: f32,
        limit: f32,
    },
    NonFiniteCommand,
    BrakeRampAtSpeed,
}

#[cfg(any(all(feature = "defmt", feature = "runtime"), test))]
const KINDS: usize = 8;
#[cfg(any(all(feature = "defmt", feature = "runtime"), test))]
const _: () = assert!(KINDS <= 32, "the pending set is one u32");

/// Record an ISR event. Out of line, so a call site costs a call, not
/// registers. Deliberately not `#[cold]`: on the MK5 bench the cold hint on
/// the seven command-rejection sites made LLVM lay out `process_commands`
/// so that every command cycle ran about 450 cycles slower.
pub(crate) fn raise(event: Event) {
    #[cfg(all(feature = "defmt", feature = "runtime"))]
    {
        let (kind, words) = event.encode();
        for (slot, word) in ARGS[kind].iter().zip(words) {
            slot.store(word, Ordering::Relaxed);
        }
        PENDING.fetch_or(1 << kind, Ordering::Release);
        WAKER.wake();
    }
    #[cfg(not(all(feature = "defmt", feature = "runtime")))]
    print(event);
}

#[cfg(all(feature = "defmt", feature = "runtime"))]
static PENDING: AtomicU32 = AtomicU32::new(0);
#[cfg(all(feature = "defmt", feature = "runtime"))]
static WAKER: embassy_sync::waitqueue::AtomicWaker = embassy_sync::waitqueue::AtomicWaker::new();
// The latest arguments of each kind. A raise racing the print can mix two
// raises' words; both describe the same event kind.
#[cfg(all(feature = "defmt", feature = "runtime"))]
static ARGS: [[AtomicU32; 3]; KINDS] = [const { [const { AtomicU32::new(0) }; 3] }; KINDS];

/// Print the events raised since the last call.
#[cfg(all(feature = "defmt", feature = "runtime"))]
pub fn drain() {
    let mut pending = PENDING.swap(0, Ordering::Acquire);
    while pending != 0 {
        let kind = pending.trailing_zeros() as usize;
        pending &= pending - 1;
        let words = ARGS[kind]
            .each_ref()
            .map(|slot| slot.load(Ordering::Relaxed));
        if let Some(event) = Event::decode(kind, words) {
            print(event);
        }
    }
}

/// Print ISR events forever. The task sleeps until [`raise`] wakes it, then
/// waits [`POLL_MS`] so events of one cycle and its neighbours print together.
#[cfg(all(feature = "defmt", feature = "runtime"))]
pub async fn run<T: crate::timer::Timer>() -> ! {
    loop {
        core::future::poll_fn(|cx| {
            WAKER.register(cx.waker());
            if PENDING.load(Ordering::Acquire) != 0 {
                core::task::Poll::Ready(())
            } else {
                core::task::Poll::Pending
            }
        })
        .await;
        T::after_millis(POLL_MS).await;
        drain();
    }
}

impl Event {
    #[cfg_attr(not(all(feature = "defmt", feature = "runtime")), allow(dead_code))]
    fn encode(self) -> (usize, [u32; 3]) {
        let f = f32::to_bits;
        match self {
            Self::FailsafeLinkLost => (0, [0; 3]),
            Self::FailsafeStoppingFault => (1, [0; 3]),
            Self::KillCutGate => (2, [0; 3]),
            Self::StopSequenceArmed {
                policy,
                terminal,
                seed_iq,
            } => (3, [policy.into(), terminal.into(), f(seed_iq)]),
            Self::StepError(e) => (4, [e as u32, 0, 0]),
            Self::ParkBrakeReleased { current, limit } => (5, [f(current), f(limit), 0]),
            Self::NonFiniteCommand => (6, [0; 3]),
            Self::BrakeRampAtSpeed => (7, [0; 3]),
        }
    }

    #[cfg_attr(not(all(feature = "defmt", feature = "runtime")), allow(dead_code))]
    fn decode(kind: usize, [w0, w1, w2]: [u32; 3]) -> Option<Self> {
        let f = f32::from_bits;
        Some(match kind {
            0 => Self::FailsafeLinkLost,
            1 => Self::FailsafeStoppingFault,
            2 => Self::KillCutGate,
            3 => Self::StopSequenceArmed {
                policy: w0 as u8,
                terminal: w1 as u8,
                seed_iq: f(w2),
            },
            4 => Self::StepError(match w0 {
                0 => StepError::NotCalibrated,
                1 => StepError::Overcurrent,
                _ => StepError::SourceLimit,
            }),
            5 => Self::ParkBrakeReleased {
                current: f(w0),
                limit: f(w1),
            },
            6 => Self::NonFiniteCommand,
            7 => Self::BrakeRampAtSpeed,
            _ => return None,
        })
    }
}

// The texts are matched by scripts/benchsuite.py ("stop sequence armed",
// "FOC step error"). Faults and command rejections are not logged: their
// values and reasons travel in the protocol.
fn print(event: Event) {
    match event {
        Event::FailsafeLinkLost => warn!("failsafe: host link lost while running"),
        Event::FailsafeStoppingFault => warn!("failsafe: stopping-class fault active"),
        Event::KillCutGate => error!("KILL fault active: cutting gate drive"),
        Event::StopSequenceArmed {
            policy,
            terminal,
            seed_iq,
        } => warn!(
            "stop sequence armed: policy={} terminal={} seed_iq={}",
            policy, terminal, seed_iq
        ),
        Event::StepError(e) => error!("FOC step error: {:?}", e),
        Event::ParkBrakeReleased { current, limit } => warn!(
            "park brake: short current {} A past the {} A limit without an angle, releasing",
            current, limit
        ),
        Event::NonFiniteCommand => warn!("Dropping non-finite driver command"),
        Event::BrakeRampAtSpeed => info!("Brake at speed: ramping to standstill first"),
    }
}

#[cfg(test)]
mod round_trip {
    use super::*;

    /// Every kind survives the word encoding the ISR and the task share.
    #[test]
    fn events_round_trip_through_their_words() {
        let events = [
            Event::FailsafeLinkLost,
            Event::FailsafeStoppingFault,
            Event::KillCutGate,
            Event::StopSequenceArmed {
                policy: 2,
                terminal: 1,
                seed_iq: -1.5,
            },
            Event::StepError(StepError::NotCalibrated),
            Event::StepError(StepError::Overcurrent),
            Event::StepError(StepError::SourceLimit),
            Event::ParkBrakeReleased {
                current: 12.0,
                limit: 10.0,
            },
            Event::NonFiniteCommand,
            Event::BrakeRampAtSpeed,
        ];
        let mut kinds = [false; KINDS];
        for event in events {
            let (kind, words) = event.encode();
            kinds[kind] = true;
            assert_eq!(Event::decode(kind, words), Some(event));
        }
        assert!(kinds.iter().all(|&seen| seen), "a kind has no test case");
    }
}
