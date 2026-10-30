"""Short localhost simulation lifecycle check; no hardware or YOLO model opens."""
from __future__ import annotations

import json
import threading
import time
from urllib.request import Request, urlopen
from urllib.error import HTTPError

from ..app import Runtime, WebServer
from ..config import load_config


def main():
    runtime = Runtime(load_config(), token="simulation-smoke-token-32-characters")
    server = WebServer(("127.0.0.1", 0), runtime)
    http = threading.Thread(target=server.serve_forever, daemon=True)
    base = f"http://127.0.0.1:{server.server_port}"
    def api(path, body=None, binary=False):
        headers = {"X-Tank-Token": runtime.token}
        if body is not None:
            headers["Content-Type"] = "application/json"
        request = Request(base+path, data=None if body is None else json.dumps(body).encode(), headers=headers)
        try:
            with urlopen(request, timeout=2) as response:
                return response.read() if binary else json.load(response)
        except HTTPError as exc:
            raise AssertionError(f"{path}: {exc.read().decode()} state={json.dumps(runtime.state())}") from exc
    def until(predicate, timeout):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            state = api("/api/state")
            if predicate(state):
                return state
            time.sleep(.05)
        raise AssertionError("Simulation deadline: " + json.dumps(state))
    started = time.monotonic()
    try:
        runtime.start()
        http.start()
        until(lambda s: s["attitude"].get("healthy") and all(c["fresh"] for c in s["cameras"].values()), 6)
        for role in ("front", "rear"):
            assert api("/api/frame/"+role, binary=True).startswith(b"\xff\xd8")
        lease = api("/api/arm", {"client_id": "smoke"})["lease"]
        for seq in range(1, 7):
            api("/api/command", dict(client_id="smoke", lease=lease, seq=seq, action="remote", v_m_s=.1, yaw_rad_s=.1))
            time.sleep(.07)
        moving = api("/api/state")
        assert moving["armed"] and moving["target_rpm"]["drive"] > 0
        api("/api/stop", {})
        stopped = api("/api/state")
        assert not stopped["arm_requested"] and all(x == 0 for x in stopped["target_rpm"].values())
        api("/api/demo", {"inverted": True, "obstacle": True})
        until(lambda s: s["attitude"].get("inverted") and s["attitude"].get("display_rotation_deg") == 180, 6)
        assert api("/api/frame/front?analysis=1", binary=True).startswith(b"\xff\xd8")
        print(json.dumps(dict(result="PASS_LOCALHOST_SIMULATION", elapsed_s=round(time.monotonic()-started, 3),
            two_jpeg_streams=True, logical_arm_remote_stop=True, imu_flip_180=True,
            synthetic_obstacle=True, actual_yolo_inference=False, actual_hardware=False)))
    finally:
        runtime.close()
        if http.is_alive():
            server.shutdown()
        server.server_close()
        http.join(timeout=2)
        assert not http.is_alive() and not runtime.loop_thread.is_alive()


if __name__ == "__main__":
    main()
