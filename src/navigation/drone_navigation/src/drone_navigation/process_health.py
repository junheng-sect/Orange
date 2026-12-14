"""Confirm local planner exit using Linux process identity, independent of topic gaps."""
from pathlib import Path
import os


def boot_id():
    try:
        return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    except OSError:
        return ''


def process_token():
    return '%s %d' % (boot_id(), os.getpid())


def _identity(pid):
    # Field 22 is the start tick. comm can contain spaces and parentheses.
    fields = Path('/proc/%d/stat' % pid).read_text().rsplit(')', 1)[1].split()
    return fields[19], fields[0]


class ProcessWatch:
    def __init__(self):
        self.boot = boot_id()
        self.observed = {}

    def observe(self, name, token):
        if not self.boot or not isinstance(token, str):
            return
        try:
            boot, raw_pid = token.split()
            pid = int(raw_pid)
            if boot != self.boot or pid <= 0:
                return
            start, state = _identity(pid)
            if state not in ('Z', 'X'):
                self.observed[name] = (pid, start)
        except (OSError, ValueError, IndexError):
            pass  # Unknown or remote identity cannot confirm death.

    def exited(self):
        for name, (pid, start) in tuple(self.observed.items()):
            try:
                current, state = _identity(pid)
                if start != current or state in ('Z', 'X'):
                    return name
            except FileNotFoundError:
                return name
            except (OSError, IndexError):
                continue
        return ''
