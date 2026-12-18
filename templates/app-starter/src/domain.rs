//! Layer 1 (Domain): Pure hardware-independent business rules (`#![no_std]`, zero MCU/OS types).

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AppDomainState {
    ticks: u32,
    pings: u32,
}

impl AppDomainState {
    pub const fn new() -> Self {
        Self { ticks: 0, pings: 0 }
    }

    pub fn on_tick(&mut self) {
        self.ticks = self.ticks.wrapping_add(1);
    }

    pub fn record_ping(&mut self) -> u32 {
        self.pings = self.pings.saturating_add(1);
        self.pings
    }

    pub const fn ticks(&self) -> u32 {
        self.ticks
    }

    pub const fn pings(&self) -> u32 {
        self.pings
    }
}

impl Default for AppDomainState {
    fn default() -> Self {
        Self::new()
    }
}
