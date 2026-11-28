//! Count raw receive entries before decoding so rejected traffic uses the same work budget.

use core::cell::Cell;

const WARNING_PERIOD_US: u64 = 1_000_000;

pub(crate) fn batch<T, U>(
    receive: impl FnMut() -> Option<T>,
    decode: impl FnMut(T) -> Option<U>,
    mut budget_reached: impl FnMut(),
) -> impl Iterator<Item = U> {
    let mut inspected = 0;
    core::iter::from_fn(receive)
        .fuse()
        .take(crate::CAN_RX_BUDGET)
        .inspect(move |_| {
            inspected += 1;
            if inspected == crate::CAN_RX_BUDGET {
                budget_reached();
            }
        })
        .filter_map(decode)
}

#[derive(Clone, Copy, Default)]
struct Warning {
    total: u32,
    last_at_us: Option<u64>,
}

impl Warning {
    fn record(&mut self, now_us: u64) -> Option<u32> {
        self.total = self.total.saturating_add(1);
        if self
            .last_at_us
            .is_none_or(|last| now_us.saturating_sub(last) >= WARNING_PERIOD_US)
        {
            self.last_at_us = Some(now_us);
            Some(self.total)
        } else {
            None
        }
    }
}

pub(crate) struct Diagnostics {
    bus: u8,
    warning: Cell<Warning>,
}

impl Diagnostics {
    pub(crate) fn new(bus: u8) -> Self {
        Self {
            bus,
            warning: Cell::new(Warning::default()),
        }
    }

    pub(crate) fn total(&self) -> u32 {
        self.warning.get().total
    }

    pub(crate) fn budget_reached(&self) {
        let mut warning = self.warning.get();
        let report = warning.record(embassy_time::Instant::now().as_micros());
        self.warning.set(warning);
        #[cfg(target_os = "none")]
        if let Some(total) = report {
            defmt::warn!(
                "CAN{} receive budget reached: {} batches total, {} raw entries per batch",
                self.bus,
                total,
                crate::CAN_RX_BUDGET
            );
        }
        #[cfg(not(target_os = "none"))]
        let _ = (report, self.bus);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn continuously_refilled_valid_traffic_stops_without_consuming_an_extra_entry() {
        let inspected = Cell::new(0);
        let reached = Cell::new(0);
        let frames = batch(
            || {
                let index = inspected.get();
                inspected.set(index + 1);
                Some((index, 1234))
            },
            Some,
            || reached.set(reached.get() + 1),
        );
        for (index, frame) in frames.enumerate() {
            assert_eq!(frame, (index, 1234));
        }
        assert_eq!(inspected.get(), crate::CAN_RX_BUDGET);
        assert_eq!(reached.get(), 1);
    }

    #[test]
    fn rejected_and_valid_entries_share_one_budget_and_keep_their_timestamps() {
        let inspected = Cell::new(0_usize);
        let reached = Cell::new(0);
        let frames = batch(
            || {
                let index = inspected.get();
                inspected.set(index + 1);
                Some(index)
            },
            |index| index.is_multiple_of(2).then_some((index, 1234)),
            || reached.set(reached.get() + 1),
        );
        for (index, frame) in frames.enumerate() {
            assert_eq!(frame, (index * 2, 1234));
        }
        assert_eq!(inspected.get(), crate::CAN_RX_BUDGET);
        assert_eq!(reached.get(), 1);
    }

    #[test]
    fn continuously_refilled_rejected_traffic_also_stops_and_reports_the_budget() {
        let inspected = Cell::new(0);
        let reached = Cell::new(0);
        let mut frames = batch(
            || {
                inspected.set(inspected.get() + 1);
                Some(())
            },
            |_| None::<()>,
            || reached.set(reached.get() + 1),
        );
        assert_eq!(frames.next(), None);
        assert_eq!(frames.next(), None);
        assert_eq!(inspected.get(), crate::CAN_RX_BUDGET);
        assert_eq!(reached.get(), 1);
    }

    #[test]
    fn an_empty_queue_ends_the_batch_even_when_new_traffic_arrives() {
        let available = Cell::new(false);
        let mut frames = batch(
            || available.get().then_some((42, 1234)),
            Some,
            || panic!("an empty queue must not exhaust the budget"),
        );
        assert_eq!(frames.next(), None);
        available.set(true);
        assert_eq!(frames.next(), None);
    }

    #[test]
    fn a_short_batch_does_not_report_exhaustion() {
        let mut entries = [None, Some((42, 1234)), None].into_iter();
        let mut frames = batch(
            || entries.next(),
            |entry| entry,
            || panic!("a short batch must not exhaust the budget"),
        );
        assert_eq!(frames.next(), Some((42, 1234)));
        assert_eq!(frames.next(), None);
    }

    #[test]
    fn an_exactly_full_batch_reports_the_budget_without_claiming_more_traffic() {
        let mut entries = (0..crate::CAN_RX_BUDGET).map(|index| (index, 1234));
        let reached = Cell::new(0);
        let frames = batch(|| entries.next(), Some, || reached.set(reached.get() + 1));
        assert_eq!(frames.count(), crate::CAN_RX_BUDGET);
        assert_eq!(reached.get(), 1);
        assert_eq!(entries.next(), None);
    }

    #[test]
    fn stopping_early_neither_drains_the_queue_nor_reports_the_budget() {
        let inspected = Cell::new(0);
        let mut frames = batch(
            || {
                inspected.set(inspected.get() + 1);
                Some((42, 1234))
            },
            Some,
            || panic!("a partial batch must not report the budget"),
        );
        assert_eq!(frames.next(), Some((42, 1234)));
        drop(frames);
        assert_eq!(inspected.get(), 1);
    }

    #[test]
    fn warnings_report_immediately_then_at_most_once_per_second_without_losing_counts() {
        let mut warning = Warning::default();
        assert_eq!(warning.record(100), Some(1));
        assert_eq!(warning.record(100), None);
        assert_eq!(warning.record(1_000_099), None);
        assert_eq!(warning.record(1_000_100), Some(4));
        assert_eq!(warning.record(1_000_101), None);
        assert_eq!(warning.record(2_000_100), Some(6));
        assert_eq!(warning.total, 6);
    }

    #[test]
    fn a_saturated_counter_keeps_warning_at_the_same_rate() {
        let mut warning = Warning {
            total: u32::MAX,
            last_at_us: Some(100),
        };
        assert_eq!(warning.record(101), None);
        assert_eq!(warning.record(1_000_100), Some(u32::MAX));
        assert_eq!(warning.total, u32::MAX);
    }
}
