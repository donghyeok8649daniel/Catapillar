"""One ordered HTTP producer with backpressure and explicit source sessions."""
import os
import time
from urllib.request import HTTPRedirectHandler, Request, build_opener
from urllib.parse import urlsplit


def sensor_token():
    token = os.environ.get("STEREO_SENSOR_TOKEN", "")
    if len(token) < 24 or not token.isascii():
        raise ValueError("Set STEREO_SENSOR_TOKEN to the same >=24-character ASCII token on Pi and server")
    return token


class RejectRedirect(HTTPRedirectHandler):
    def redirect_request(self, request, response, code, message, headers, new_url):
        raise ValueError("Sensor endpoint redirected; configure its final URL explicitly")


def send_packets(url, packets, stop=None, realtime=False):
    parts = urlsplit(url)
    if parts.scheme not in ("http", "https") or not parts.hostname or parts.username or parts.password or parts.query or parts.fragment:
        raise ValueError("Expected an HTTP(S) server URL without embedded credentials")
    endpoint = url.rstrip("/") + "/api/ingest"
    token = sensor_token()
    opener = build_opener(RejectRedirect())
    wall_start = time.perf_counter()
    first = None
    for packet in packets:
        if stop is not None and stop.is_set():
            break
        if first is None:
            first = packet.left_t
        if realtime:
            delay = wall_start + packet.left_t-first-time.perf_counter()
            if delay > 0:
                time.sleep(delay)
        request = Request(endpoint, packet.encode(), {"Content-Type": "application/octet-stream", "X-Slam-Sensor-Token": token}, method="POST")
        with opener.open(request, timeout=5) as response:
            if response.status != 202:
                raise OSError("Receiver rejected stereo packet")
        # A rejected/lost response ends this producer. No uncertain retransmission
        # of an already accepted frame and no automatic source-session rollover.
