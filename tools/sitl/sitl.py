"""Starts and stops one ArduCopter SITL process without MAVProxy.

The command line follows Tools/autotest/sim_vehicle.py (Copter-4.7.3) for
"-f quad": --model + --defaults copter.parm, followed by our parameter files.
SITL listens on TCP 5760 + 10 * I (SERIAL0) and boots only after a client has
connected there; SERIAL1 listens on TCP 5762 + 10 * I. A client may disconnect
and connect again: on Linux SITL keeps running (it exits on a SERIAL0
disconnect only when built for Cygwin, AP_HAL_SITL/UARTDriver.cpp; checked by
experiment on 2026-12-30).
"""

import socket
import subprocess
from pathlib import Path


class SitlError(RuntimeError):
    pass


class Sitl:
    def __init__(self, binary, defaults, workdir, settings):
        """defaults: parameter files, loaded in this order (later files win)."""
        self.binary = Path(binary)
        self.defaults = [Path(p) for p in defaults]
        if any("," in str(p) for p in self.defaults):
            raise SitlError("a --defaults path must not contain a comma (the separator)")
        self.workdir = Path(workdir)
        self.settings = settings
        self.proc = None
        self._log = None

    @property
    def command(self):
        s = self.settings
        return [
            str(self.binary), "-w", "--model", s.model, "--speedup", str(s.speedup),
            "--defaults", ",".join(str(p) for p in self.defaults), "--sim-address=127.0.0.1",
            f"-I{s.instance}", "--home", s.home,
        ]

    @property
    def url(self):
        """SERIAL0."""
        return f"tcp:127.0.0.1:{self.settings.port}"

    @property
    def serial1_url(self):
        return f"tcp:127.0.0.1:{self.settings.serial1_port}"

    def start(self):
        # Never attach to a simulator someone else started: its state is unknown.
        # Binding to the port (instead of connecting) does not disturb a running
        # SITL; SO_REUSEADDR ignores connections of a previous run in TIME_WAIT.
        for port in (self.settings.port, self.settings.serial1_port):
            with socket.socket() as probe:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                try:
                    probe.bind(("127.0.0.1", port))
                except OSError:
                    raise SitlError(f"TCP port {port} is busy: another SITL running?") from None
        self.workdir.mkdir(parents=True, exist_ok=True)  # eeprom.bin and logs/ go here
        self._log = open(self.workdir.parent / "sitl.log", "wb")
        self.proc = subprocess.Popen(
            self.command, cwd=self.workdir, stdin=subprocess.DEVNULL,
            stdout=self._log, stderr=subprocess.STDOUT, start_new_session=True)

    def check_alive(self):
        if self.proc is None or self.proc.poll() is not None:
            code = None if self.proc is None else self.proc.returncode
            raise SitlError(f"SITL is not running (exit code {code}), see sitl.log")

    def stop(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        if self._log:
            self._log.close()
            self._log = None
