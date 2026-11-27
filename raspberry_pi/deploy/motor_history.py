"""Sidecar for tracked-monitor/pi_bridge.py. All disk I/O stays off the Qt control thread."""
import json
from pathlib import Path
import queue
import threading
import time


class MotorHistory:
    def __init__(self):
        self.pending = queue.Queue(maxsize=2048)
        self.dropped = 0
        threading.Thread(target=self.write, name="motor-command-log", daemon=True).start()

    def accepted(self, sequence, sent_ns, outputs):
        try:
            self.pending.put_nowait(dict(type="node_accepted", sequence=sequence, sent_ns=sent_ns,
                                         ack_ns=time.monotonic_ns(), outputs=outputs, dropped=self.dropped))
        except queue.Full:
            self.dropped += 1

    def write(self):
        path = Path.home()/".local/state/catapillar/motor.jsonl"
        packet = None
        while True:
            try:
                path.parent.mkdir(parents=True, exist_ok=True)
                boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
                with path.open("a", encoding="utf-8", buffering=1) as stream:
                    while True:
                        if packet is None:
                            packet = self.pending.get()
                        packet["boot_id"] = boot
                        stream.write(json.dumps(packet, separators=(",", ":"))+"\n")
                        packet = None
            except OSError:
                time.sleep(2)
