//! What the sensorless start sequencer did, for `req/diag`
//! ([`StartupDiag`]): counters since boot and the trace of the last start.
//!
//! The recording calls run in the current-loop ISR, on events only, and
//! stay out of line so the cycles without one keep their shape (not
//! `#[cold]`, see `isr_log::raise`). The control ISR hands a copy to the
//! diag store at the service cadence, and only after something changed.

use heapless::Deque;

use crate::types::diag::{
    STARTUP_TRACE_EVENTS, StartupCounters, StartupDiag, StartupEvent, StartupEventKind,
    StartupTrace,
};

use super::startup::StartupPhase;

/// Control cycles between two `Holding` samples (about half a second at
/// 15 kHz).
const HOLD_SAMPLE_CYCLES: u32 = 8192;

#[derive(Debug)]
pub(crate) struct StartupRecorder {
    counters: StartupCounters,
    trace: Option<Trace>,
    /// Set by every record; cleared when a copy is taken.
    dirty: bool,
    /// Phase in the last copy taken.
    published_phase: StartupPhase,
    hold_cycles: u32,
}

#[derive(Debug)]
struct Trace {
    start: u32,
    direction: i8,
    angle0: f32,
    elapsed_s: f32,
    events: Deque<StartupEvent, STARTUP_TRACE_EVENTS>,
    dropped: u16,
}

impl Default for StartupRecorder {
    fn default() -> Self {
        Self {
            counters: StartupCounters::default(),
            trace: None,
            dirty: false,
            published_phase: StartupPhase::Inactive,
            hold_cycles: 0,
        }
    }
}

impl StartupRecorder {
    /// A start begins from `angle0` in `direction`.
    #[inline(never)]
    pub(crate) fn begin(&mut self, angle0: f32, direction: f32) {
        self.counters.starts = self.counters.starts.wrapping_add(1);
        self.trace = Some(Trace {
            start: self.counters.starts,
            direction: if direction < 0.0 { -1 } else { 1 },
            angle0,
            elapsed_s: 0.0,
            events: Deque::new(),
            dropped: 0,
        });
        self.hold_cycles = 0;
        self.dirty = true;
    }

    /// Drive engaged while the observer already tracked.
    #[inline(never)]
    pub(crate) fn skipped(&mut self) {
        self.counters.skipped = self.counters.skipped.wrapping_add(1);
        self.dirty = true;
    }

    /// One control cycle of sequencing went by.
    #[inline(always)]
    pub(crate) fn advance(&mut self, dt_s: f32) {
        if let Some(trace) = &mut self.trace {
            trace.elapsed_s += dt_s;
        }
    }

    /// Whether this holding cycle is due for a `Holding` sample.
    #[inline(always)]
    pub(crate) fn hold_sample_due(&mut self) -> bool {
        self.hold_cycles = self.hold_cycles.wrapping_add(1);
        self.hold_cycles.is_multiple_of(HOLD_SAMPLE_CYCLES)
    }

    #[inline(never)]
    pub(crate) fn record(&mut self, kind: StartupEventKind) {
        let counters = &mut self.counters;
        match kind {
            StartupEventKind::CaughtSpinning { .. } => {
                counters.caught_spinning = counters.caught_spinning.wrapping_add(1);
            }
            StartupEventKind::Probe { result, .. } => {
                counters.probes = counters.probes.wrapping_add(1);
                let count = match result {
                    crate::types::diag::ProbeResult::Confirmed => &mut counters.confirmed,
                    crate::types::diag::ProbeResult::Unconfirmed => &mut counters.unconfirmed,
                    crate::types::diag::ProbeResult::Seeded => &mut counters.seeded,
                };
                *count = count.wrapping_add(1);
            }
            StartupEventKind::Recycled => {
                counters.recycles = counters.recycles.wrapping_add(1);
            }
            StartupEventKind::Phase { .. } | StartupEventKind::Holding { .. } => {}
        }
        if let Some(trace) = &mut self.trace {
            let event = StartupEvent {
                t_ms: (trace.elapsed_s * 1000.0) as u32,
                kind,
            };
            if trace.events.is_full() {
                trace.events.pop_front();
                trace.dropped = trace.dropped.saturating_add(1);
            }
            let _ = trace.events.push_back(event);
        }
        self.dirty = true;
    }

    /// Hand a copy to `publish` when something changed since the last one.
    /// The copy is built out of line, so the caller's frame does not carry
    /// it.
    pub(crate) fn publish(&mut self, phase: StartupPhase, publish: fn(StartupDiag)) {
        if self.dirty || phase != self.published_phase {
            self.publish_now(phase, publish);
        }
    }

    #[inline(never)]
    fn publish_now(&mut self, phase: StartupPhase, publish: fn(StartupDiag)) {
        publish(self.snapshot(phase));
    }

    fn snapshot(&mut self, phase: StartupPhase) -> StartupDiag {
        self.dirty = false;
        self.published_phase = phase;
        StartupDiag {
            counters: self.counters,
            last: self.trace.as_ref().map(|trace| StartupTrace {
                start: trace.start,
                direction: trace.direction,
                angle0: trace.angle0,
                phase,
                events: trace.events.iter().copied().collect(),
                dropped: trace.dropped,
            }),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::diag::ProbeResult;

    fn probe(result: ProbeResult) -> StartupEventKind {
        StartupEventKind::Probe {
            result,
            velocity: 100.0,
            angle: 1.0,
            claim_velocity: 110.0,
            claim_angle: 1.1,
            emf: [0.1, 0.2],
        }
    }

    fn take(rec: &mut StartupRecorder, phase: StartupPhase) -> Option<StartupDiag> {
        (rec.dirty || phase != rec.published_phase).then(|| rec.snapshot(phase))
    }

    #[test]
    fn counts_and_keeps_the_latest_events() {
        let mut rec = StartupRecorder::default();
        assert!(take(&mut rec, StartupPhase::Inactive).is_none());
        rec.skipped();
        rec.begin(0.5, -1.0);
        for _ in 0..STARTUP_TRACE_EVENTS + 3 {
            rec.advance(0.001);
            rec.record(probe(ProbeResult::Unconfirmed));
        }
        rec.record(StartupEventKind::Recycled);
        rec.record(probe(ProbeResult::Confirmed));
        let diag = take(&mut rec, StartupPhase::Inactive).expect("changed");
        assert_eq!(diag.counters.starts, 1);
        assert_eq!(diag.counters.skipped, 1);
        assert_eq!(diag.counters.probes, STARTUP_TRACE_EVENTS as u32 + 4);
        assert_eq!(diag.counters.unconfirmed, STARTUP_TRACE_EVENTS as u32 + 3);
        assert_eq!(diag.counters.confirmed, 1);
        assert_eq!(diag.counters.recycles, 1);
        let trace = diag.last.expect("a start");
        assert_eq!((trace.start, trace.direction), (1, -1));
        assert_eq!(trace.events.len(), STARTUP_TRACE_EVENTS);
        assert_eq!(trace.dropped, 5);
        assert_eq!(
            trace.events.last().map(|e| e.kind),
            Some(probe(ProbeResult::Confirmed))
        );
        assert!(trace.events.windows(2).all(|w| w[0].t_ms <= w[1].t_ms));
        assert!(
            take(&mut rec, StartupPhase::Inactive).is_none(),
            "nothing new"
        );
        assert!(
            take(&mut rec, StartupPhase::Ramp).is_some(),
            "phase changed"
        );
    }
}
