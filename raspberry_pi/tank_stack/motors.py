"""Legacy FEED/CTRL speed adapter. Never uses BENCH ARM/RUN or V5/CMDC4.

Explicit operator arm requests a zero-reference handshake. Both axes STOP on
errors; no reconnection/rearming. Board/firmware IDs are external declarations.
"""
from __future__ import annotations

import math
import os
import re
import stat
import time
from .clock import monotonic

ROLES = ("drive", "steering")
STOP = b"\nSTOP\n"


class SerialPair:
    def __init__(self, config, *, factory=None, clock=monotonic):
        self.clock, self.config = clock, config
        self.ports, self.state, self.pending = {}, {}, {}
        self.buffers = {r: bytearray() for r in ROLES}
        self.discard = dict.fromkeys(ROLES, False)
        self.live, self.confirmed = False, False
        self.failed = None
        self.stop_errors = {}
        self.stop_sent = False
        self.expected_seq = {}
        if factory is None:
            import serial
            def factory(path):
                args = dict(port=None, baudrate=115200, timeout=0, write_timeout=.02)
                if os.name == "posix":
                    args["exclusive"] = True
                p = serial.Serial(**args)
                p.dtr = p.rts = False
                p.port = path
                try:
                    p.open()
                    p.reset_input_buffer()
                    return p
                except BaseException:
                    p.close()
                    raise
        paths = [config[r+"_port"] for r in ROLES]
        if not all(type(x) is str and x for x in paths) or os.path.realpath(paths[0]) == os.path.realpath(paths[1]):
            raise ValueError("Two distinct explicit motor ports required")
        if factory is not None and all(os.path.exists(x) for x in paths):
            a, b = [os.stat(x) for x in paths]
            if ((stat.S_ISCHR(a.st_mode) and stat.S_ISCHR(b.st_mode) and a.st_rdev == b.st_rdev)
                    or (a.st_dev, a.st_ino) == (b.st_dev, b.st_ino)):
                raise ValueError("Motor ports alias the same device")
        try:
            for role, path in zip(ROLES, paths):
                self.ports[role] = factory(path)
        except BaseException:
            self.close()
            raise

    def _write(self, role, payload):
        start = self.clock()
        n = self.ports[role].write(payload)
        elapsed = self.clock()-start
        if n != len(payload) or not 0 <= elapsed <= .04:
            raise OSError("Short or overdue UART write")

    def _feed(self, role, line, now):
        if not line.startswith("FEED,"):
            if line.startswith(("BENCH,", "PROTO", "EPOCH", "CMDC")):
                raise ValueError("Firmware protocol mismatch; legacy FEED/CTRL required")
            return
        fields = line.split(",")
        if len(fields) != 9 or any(not re.fullmatch(r"[+-]?[0-9]+(?:\.[0-9]+)?", x) for x in fields[1:]):
            raise ValueError("Malformed FEED")
        for i in (1, 5, 6, 7, 8):
            if not fields[i].isdigit():
                raise ValueError("FEED integer required")
        sample, angle, rpm, applied, valid, mode, fault, seq = (int(fields[1]), float(fields[2]), float(fields[3]),
            float(fields[4]), int(fields[5]), int(fields[6]), int(fields[7]), int(fields[8]))
        if (not all(math.isfinite(x) and abs(x) < 1e6 for x in (angle, rpm, applied))
                or not 0 <= sample <= 0xffffffff or not 0 <= seq <= 0xffffffff
                or valid not in (0, 1) or mode not in (0, 1, 2) or not 0 <= fault <= 255):
            raise ValueError("FEED field range")
        old = self.state.get(role)
        advanced_at, advances = now, 0
        if old:
            delta = (sample-old["sample_ms"]) & 0xffffffff
            if ((seq-old["seq"]) & 0xffffffff) >= 0x80000000:
                raise ValueError("Control sequence reset")
            if delta >= 0x80000000 or (delta and delta/1000 > now-old["received_at"]+.05):
                raise ValueError("Encoder clock reset or queued source time")
            advanced_at = now if delta else old["advanced_at"]
            advances = old["advances"]+int(delta > 0)
        self.state[role] = dict(sample_ms=sample, rpm=rpm, applied=applied, valid=bool(valid), mode=mode,
            fault=fault, seq=seq, received_at=now, advanced_at=advanced_at, advances=advances)
        pending = self.pending.get(role)
        boot_stop_in_flight = (pending is not None and pending["idle"] and seq != pending["seq"]
                              and fault == 4 and mode == 0 and applied == 0 and now-pending["sent_at"] < .25)
        if self.live and role in self.pending:
            pending = self.pending[role]
            if seq == pending["seq"] and sample != pending["sample"]:
                if fault or (pending["idle"] and (mode != 0 or applied != 0)):
                    raise ValueError("Fault or nonzero idle handshake")
                del self.pending[role]
            elif 0 < ((seq-pending["seq"]) & 0xffffffff) < 0x80000000:
                raise ValueError("Unexpected control writer")
        elif self.live and role in self.expected_seq and seq != self.expected_seq[role]:
            raise ValueError("Unexpected control writer")
        if self.live and ((fault and not boot_stop_in_flight) or not valid):
            raise ValueError("STM fault or invalid encoder")

    def poll(self, now):
        if self.failed:
            return
        try:
            for role, port in self.ports.items():
                data = port.read(1024)
                if len(data) >= 1024:
                    raise ValueError("UART backlog")
                for x in data:
                    if x == 10:
                        if not self.discard[role] and self.buffers[role]:
                            self._feed(role, self.buffers[role].decode("ascii").rstrip("\r"), now)
                        self.buffers[role].clear()
                        self.discard[role] = False
                    elif not self.discard[role]:
                        if x > 126 or (x < 32 and x != 13) or len(self.buffers[role]) >= 255:
                            self.buffers[role].clear()
                            self.discard[role] = True
                            raise ValueError("Damaged UART frame")
                        self.buffers[role].append(x)
            if self.live and any(now-p["sent_at"] >= .25 for p in self.pending.values()):
                raise ValueError("Control ACK timeout")
            if self.live and not self.pending:
                self.confirmed = True
        except Exception as exc:
            self.failed = str(exc)
            self.stop()

    def problem(self, now):
        if self.failed:
            return self.failed
        for role in ROLES:
            s = self.state.get(role)
            if not s or not 0 <= now-s["received_at"] < .2 or not 0 <= now-s["advanced_at"] < .12 or s["advances"] < 2:
                return role+"_encoder_stale"
            if not s["valid"] or (s["fault"] & ~4 if not self.live else s["fault"]):
                return role+"_fault"
        return "arming" if self.live and not self.confirmed else None

    def _ctrl(self, role, rpm, now, idle=False):
        state = self.state[role]
        seq = (state["seq"]+1) & 0xffffffff
        payload = f"CTRL,{seq},{state['sample_ms']},{rpm:.3f},{rpm:.3f},0\nMODE,PID\n".encode("ascii")
        self._write(role, payload)
        self.pending[role] = dict(seq=seq, sample=state["sample_ms"], sent_at=now, idle=idle)
        self.expected_seq[role] = seq

    def arm(self, now):
        if self.failed or self.problem(now):
            raise ValueError(self.failed or self.problem(now))
        if any(s["mode"] != 0 or s["applied"] != 0 for s in self.state.values()):
            raise ValueError("Both boards must initially report idle")
        self.live, self.confirmed, self.stop_sent = True, False, False
        try:
            for role in ROLES:
                self._ctrl(role, 0., now, idle=True)
        except BaseException:
            self.stop()
            raise

    def send(self, rpms, now):
        if not self.live or self.problem(now) not in (None, "arming"):
            raise ValueError("Motor session is not ready")
        if not self.confirmed:
            return
        try:
            for role in ROLES:
                rpm = float(rpms[role])
                if not math.isfinite(rpm) or abs(rpm) > self.config["rpm_limit"]:
                    raise ValueError("RPM output limit")
                if role not in self.pending:
                    self._ctrl(role, rpm, now)
        except BaseException:
            self.stop()
            raise

    def stop(self):
        # No writes from a receive-only session; once live, attempt BOTH axes.
        if self.live and not self.stop_sent:
            self.stop_sent = True
            for role in ROLES:
                try:
                    self._write(role, STOP)
                except BaseException as exc:
                    self.stop_errors[role] = str(exc)
        self.live, self.confirmed = False, False
        self.pending.clear()

    def measured(self):
        return {role: self.state.get(role, {}).get("rpm", 0.) for role in ROLES}

    def snapshot(self):
        return dict(boards=self.state.copy(), logical_handshake_confirmed=self.confirmed,
                    physical_armed=None, error=self.failed, stop_write_errors=self.stop_errors.copy())

    def close(self):
        self.stop()
        for p in self.ports.values():
            p.close()
