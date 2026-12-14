//! `watchdog_core` — pure `std`-only core of the Phase 3 Rust watchdog.
//!
//! Contract: `docs/phase3_contract.md` (v1.0.0). Hard rules (§1, §12):
//!
//! - zero non-`std` dependencies;
//! - the core **never reads a clock** — all time is passed in as `now_ns: u64`
//!   (monotonic nanoseconds), which keeps `cargo test` offline and
//!   deterministic;
//! - single-threaded, `&mut self`, no interior mutability, no locks; the ROS
//!   node owns one `Mutex<Watchdog>` and never holds it across I/O.
//!
//! Modules are public and re-exported at the crate root so `watchdog_node`
//! and tests depend only on `watchdog_core` paths.

pub mod config;
pub mod health;
pub mod metrics;
pub mod watchdog;

pub use config::{ActuationConfig, Config, ConfigError, ResidualConfig, StalePair, StaleThresholds};
pub use metrics::{ChannelClass, ChannelId, ChannelStats, UnknownChannel};
