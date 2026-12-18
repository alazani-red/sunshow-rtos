//! Layer 2 (Use Case & Ports): Application orchestration depending only on abstract ports & domain.

use crate::domain::AppDomainState;

pub trait AppControlPort {
    fn status(&self) -> (u32, u32);
    fn ping(&mut self) -> u32;
    fn request_quit(&mut self);
}

pub struct AppUseCase {
    domain: AppDomainState,
    quit_requested: bool,
}

impl AppUseCase {
    pub const fn new() -> Self {
        Self {
            domain: AppDomainState::new(),
            quit_requested: false,
        }
    }

    pub fn step_tick(&mut self) {
        self.domain.on_tick();
    }

    pub const fn is_quit_requested(&self) -> bool {
        self.quit_requested
    }
}

impl Default for AppUseCase {
    fn default() -> Self {
        Self::new()
    }
}

impl AppControlPort for AppUseCase {
    fn status(&self) -> (u32, u32) {
        (self.domain.ticks(), self.domain.pings())
    }

    fn ping(&mut self) -> u32 {
        self.domain.record_ping()
    }

    fn request_quit(&mut self) {
        self.quit_requested = true;
    }
}
