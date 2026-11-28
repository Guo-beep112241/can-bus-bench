//! Soft assertions: `check!(condition, "message", args...)` says whether `condition` holds and,
//! when it does not, counts and logs the failure, but never panics, so a robot keeps running on a
//! reading or a command that breaks an assumption.
//!
//! - Each `check!` counts its own failures, and all of them add to `total`, which a board can
//!   show or relay.
//! - A failure is logged with `defmt::warn!` when the calling crate has a `defmt` feature and it
//!   is on, so a crate using `check!` declares one: `defmt = ["dep:defmt"]`. Otherwise it is only
//!   counted.
//! - Each `check!` logs its 1st, 2nd, 4th, 8th... failure, so one that fails every tick cannot
//!   flood the log. Past the first, a second line gives the count.
//! - With the `std` feature, failures are also counted per thread, `failures_on_this_thread`, so
//!   a host test can see its own checks fail without seeing another test's.

#![no_std]
#![forbid(unsafe_code)]

#[cfg(any(test, feature = "std"))]
extern crate std;

use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

static TOTAL: AtomicU32 = AtomicU32::new(0);

#[cfg(any(test, feature = "std"))]
std::thread_local! {
    static THREAD: core::cell::Cell<u32> = const { core::cell::Cell::new(0) };
}

/// Every `check!`'s failures since boot, wrapping at `u32::MAX`.
pub fn total() -> u32 {
    TOTAL.load(Relaxed)
}

/// The failures of the `check!`s run on this thread: a host test's own.
#[cfg(any(test, feature = "std"))]
pub fn failures_on_this_thread() -> u32 {
    THREAD.with(|failures| failures.get())
}

/// One `check!`'s failures. `check!` makes one per call site; nothing else needs to.
pub struct Site(AtomicU32);

impl Site {
    /// `const`, for `check!`'s `static`.
    pub const fn new() -> Self {
        Self(AtomicU32::new(0))
    }

    /// Counts a failure, and returns this site's count, the first being 1.
    pub fn fail(&self) -> u32 {
        TOTAL.fetch_add(1, Relaxed);
        #[cfg(any(test, feature = "std"))]
        THREAD.with(|failures| failures.set(failures.get().wrapping_add(1)));
        self.0.fetch_add(1, Relaxed).wrapping_add(1)
    }
}

impl Default for Site {
    fn default() -> Self {
        Self::new()
    }
}

/// Whether a site's `failures`th failure is logged: the 1st, 2nd, 4th, 8th...
pub const fn logged(failures: u32) -> bool {
    failures.is_power_of_two()
}

/// Says whether `$cond` holds; when it does not, counts the failure and, through the calling
/// crate's `defmt` feature, logs `$msg` with `$arg`s. `$msg` is a `defmt` format string.
#[macro_export]
macro_rules! check {
    ($cond:expr, $msg:literal $(, $arg:expr)* $(,)?) => {{
        let holds: bool = $cond;
        if !holds {
            static SITE: $crate::Site = $crate::Site::new();
            let failures = SITE.fail();
            #[cfg(feature = "defmt")]
            if $crate::logged(failures) {
                ::defmt::warn!($msg $(, $arg)*);
                if failures > 1 {
                    ::defmt::warn!("(the check above has failed {=u32} times)", failures);
                }
            }
            #[cfg(not(feature = "defmt"))]
            let _ = (failures $(, &$arg)*);
        }
        holds
    }};
}

#[cfg(test)]
mod tests {
    use super::*;

    fn positive(x: i32) -> bool {
        check!(x > 0, "{} is not positive", x)
    }

    #[test]
    fn a_failed_check_is_counted_and_returned_without_panicking() {
        let before = failures_on_this_thread();
        let total_before = total();
        assert!(positive(1));
        assert_eq!(failures_on_this_thread(), before);
        assert!(!positive(-1));
        assert!(!positive(0));
        assert_eq!(failures_on_this_thread(), before + 2);
        assert!(total() >= total_before + 2);
    }

    #[test]
    fn a_site_logs_its_first_second_fourth_and_eighth_failures() {
        let site = Site::new();
        let logged: [bool; 8] = core::array::from_fn(|_| logged(site.fail()));
        assert_eq!(logged, [true, true, false, true, false, false, false, true]);
    }
}
