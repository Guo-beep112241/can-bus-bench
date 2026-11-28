use embassy_time::{Duration, Instant};

/// An input's latest value and the `Instant` it arrived, readable only while it is younger than
/// its timeout.
#[derive(Clone, Copy, Debug)]
pub struct Expiring<T> {
    timeout: Duration,
    latest: Option<(T, Instant)>,
}

impl<T> Expiring<T> {
    /// A zero `timeout` makes every value stale.
    pub const fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            latest: None,
        }
    }

    /// Replaces the value with `value`, which arrived at `at`.
    pub fn update(&mut self, value: T, at: Instant) {
        self.latest = Some((value, at));
    }

    /// The latest value while it is less than `timeout` from `now`, which must be a clock
    /// reading, not a scheduled tick time. A value stamped after `now`, received while the tick
    /// ran, is fresh until it is `timeout` ahead.
    pub fn get(&self, now: Instant) -> Option<&T> {
        let (value, at) = self.latest.as_ref()?;
        let apart = now
            .saturating_duration_since(*at)
            .max(at.saturating_duration_since(now));
        (apart < self.timeout).then_some(value)
    }

    /// When the latest value arrived, fresh or not, for recovery timers longer than `timeout`.
    pub fn received_at(&self) -> Option<Instant> {
        self.latest.as_ref().map(|(_, at)| *at)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TIMEOUT: Duration = Duration::from_millis(20);

    fn at(ms: u64) -> Instant {
        Instant::from_millis(ms)
    }

    #[test]
    fn nothing_is_fresh_before_the_first_value() {
        let input = Expiring::<u8>::new(TIMEOUT);
        assert_eq!(input.get(at(0)), None);
        assert_eq!(input.received_at(), None);
    }

    #[test]
    fn a_value_is_fresh_until_its_timeout_has_passed() {
        let mut input = Expiring::new(TIMEOUT);
        input.update(7, at(100));
        assert_eq!(input.get(at(100)), Some(&7));
        assert_eq!(input.get(at(119)), Some(&7));
        assert_eq!(input.get(at(120)), None);
        assert_eq!(input.received_at(), Some(at(100)));
    }

    #[test]
    fn a_value_stamped_after_now_expires_from_its_own_stamp() {
        let mut input = Expiring::new(TIMEOUT);
        input.update(7, at(101));
        assert_eq!(input.get(at(100)), Some(&7));
        assert_eq!(input.get(at(120)), Some(&7));
        assert_eq!(input.get(at(121)), None);
    }

    #[test]
    fn a_value_stamped_a_timeout_ahead_of_now_is_stale() {
        let mut input = Expiring::new(TIMEOUT);
        input.update(7, at(1_000));
        assert_eq!(input.get(at(981)), Some(&7));
        assert_eq!(input.get(at(980)), None);
    }

    #[test]
    fn every_value_replaces_the_last_whatever_its_stamp() {
        let mut input = Expiring::new(TIMEOUT);
        input.update(1, at(1_000));
        input.update(2, at(100));
        assert_eq!(input.get(at(110)), Some(&2));
        assert_eq!(input.received_at(), Some(at(100)));
    }
}
