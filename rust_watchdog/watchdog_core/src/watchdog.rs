//! Deterministic watchdog state machine (phase3_contract.md §5, §6, §7).
//!
//! Placeholder module for the follow-up task: the `Watchdog` struct that owns
//! the four `ChannelStats`, ingests observations (`ImuObs`, `OdomObs`,
//! `SafetyObs`, `CommandObs`), evaluates residuals R1–R7, computes the
//! `Overall` level, and drives the conservative actuation policy. All time
//! will be supplied as `now_ns: u64`; this module will never read a clock.
//! Intentionally minimal so `lib.rs` module re-exports resolve in the
//! meantime.
