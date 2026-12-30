"""ATmega4809 の稼働中に PICkit 4 / UPDI で診断情報を取得する。"""

import argparse
from contextlib import ExitStack
import sys
import time

import mailbox
from mailbox import (
    BOOT,
    BOOT_ROW,
    COMMANDS,
    FAULTS,
    HELP,
    MAGIC,
    MAILBOX_SIZE,
    OPS,
    PAGE_SLOTS,
    STATES,
    SUMMARY,
    SUMMARY_ROW,
    TASKS,
    TASK_ROW,
    UnsupportedDiagnostics,
    crc8,
    decode,
    request,
    text,
)
from pickit4 import ATMEGA4809_WINDOW, MAX_READ, SRAM_END, SRAM_START, session

__all__ = [
    "BOOT",
    "BOOT_ROW",
    "COMMANDS",
    "FAULTS",
    "HELP",
    "MAGIC",
    "MAILBOX_SIZE",
    "MAX_READ",
    "OPS",
    "PAGE_SLOTS",
    "SRAM_END",
    "SRAM_START",
    "STATES",
    "SUMMARY",
    "SUMMARY_ROW",
    "TASKS",
    "TASK_ROW",
    "Terminal",
    "UnsupportedDiagnostics",
    "crc8",
    "decode",
    "discover",
    "main",
    "request",
    "session",
    "text",
]


def discover(link, window=ATMEGA4809_WINDOW):
    return mailbox.discover(link, window, clock=time)


class Terminal(mailbox.Terminal):
    def __init__(self, link, window=None):
        super().__init__(
            link,
            window if window is not None else getattr(link, "window", ATMEGA4809_WINDOW),
            clock=time,
        )


def enable_completion():
    try:
        import readline
    except ImportError:
        return

    def complete(prefix, state):
        matches = [cmd for cmd in COMMANDS if cmd.startswith(prefix)]
        return matches[state] if state < len(matches) else None

    readline.set_completer_delims("")
    readline.set_completer(complete)
    readline.parse_and_bind("bind ^I rl_complete" if "libedit" in (readline.__doc__ or "")
                            else "tab: complete")


def lines():
    if sys.stdin.isatty():
        enable_completion()
        print(HELP)
        while True:
            try:
                yield input("updi> ")
            except EOFError:
                return
    else:
        yield from sys.stdin


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog=HELP)
    parser.add_argument("-c", "--command", action="append", choices=COMMANDS, metavar="CMD",
                        help="指定順に実行して終了（複数回指定可）")
    args = parser.parse_args()
    with ExitStack() as stack:
        terminal = None
        for raw in args.command or lines():
            line = raw.strip()
            if not line:
                continue
            if line in ("exit", "quit"):
                break
            if line == "help":
                print(HELP)
            elif line not in COMMANDS:
                print(f"使用可能なコマンド  {HELP}", file=sys.stderr)
                if not sys.stdin.isatty():
                    return 2
            else:
                if terminal is None:
                    terminal = Terminal(stack.enter_context(session()))
                try:
                    print(terminal.command(line), flush=True)
                except UnsupportedDiagnostics as exc:
                    if not sys.stdin.isatty() or args.command:
                        raise
                    print(exc, file=sys.stderr)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, RuntimeError, ValueError) as exc:
        sys.exit(f"UPDI シェルを終了しました。{exc}")
