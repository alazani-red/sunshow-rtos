//! Layer 3 (Interface Adapters): Dependency-injected Interactive Shell handlers (zero globals, zero `core::fmt`).

use crate::usecase::AppControlPort;
use sunshow_hal::{HalError, SerialPort};
use sunshow_subsys::{ShellCommand, write_u32_dec};

pub struct AppShellContext<'a, P: AppControlPort> {
    pub port: &'a mut P,
    pub board_name: &'static str,
}

fn cmd_ping<P: AppControlPort>(
    ctx: &mut AppShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    let count = ctx.port.ping();
    io.write_bytes(b"pong #")?;
    write_u32_dec(io, count)?;
    io.write_bytes(b"\r\n")
}

fn cmd_status<P: AppControlPort>(
    ctx: &mut AppShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    let (ticks, pings) = ctx.port.status();
    io.write_bytes(b"board=")?;
    io.write_bytes(ctx.board_name.as_bytes())?;
    io.write_bytes(b" ticks=")?;
    write_u32_dec(io, ticks)?;
    io.write_bytes(b" pings=")?;
    write_u32_dec(io, pings)?;
    io.write_bytes(b"\r\n")
}

fn cmd_quit<P: AppControlPort>(
    ctx: &mut AppShellContext<'_, P>,
    _args: &[&str],
    io: &mut dyn SerialPort,
) -> Result<(), HalError> {
    io.write_bytes(b"Bye!\r\n")?;
    ctx.port.request_quit();
    Ok(())
}

pub const fn build_app_commands<'a, P: AppControlPort>()
-> [ShellCommand<AppShellContext<'a, P>>; 3] {
    [
        ShellCommand {
            name: "ping",
            summary: "Increment ping counter in domain layer",
            handler: cmd_ping,
        },
        ShellCommand {
            name: "status",
            summary: "Display board name, tick count, and ping count",
            handler: cmd_status,
        },
        ShellCommand {
            name: "quit",
            summary: "Exit QEMU emulator via ARM Semihosting",
            handler: cmd_quit,
        },
    ]
}
