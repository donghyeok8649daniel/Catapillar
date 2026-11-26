"""Record two unmodified MJPEG streams and index V4L2 exposure timestamps."""
import argparse
import csv
import os
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor
from decimal import Decimal
from pathlib import Path


def record(role, folder, count):
    video = folder / f"{role}.mjpg"
    log = folder / f"{role}.log"
    with log.open("wb") as output:
        subprocess.run([
            "v4l2-ctl", "-d", os.environ[f"CAM_{role}"],
            "--set-fmt-video=width=1280,height=720,pixelformat=MJPG",
            "--set-parm=30", "--stream-mmap", f"--stream-count={count}",
            f"--stream-to={video}", "--verbose",
        ], stdout=output, stderr=subprocess.STDOUT, check=True, timeout=count / 10 + 15)
    pattern = r"cap dqbuf:.*?seq:\s*(\d+) bytesused:\s*(\d+) ts:\s*([\d.]+).*?\(ts-monotonic, ts-src-soe\)"
    rows = []
    offset = 0
    for seq, size, stamp in re.findall(pattern, log.read_text(errors="replace")):
        rows.append((int(seq), int(Decimal(stamp) * 1_000_000), offset, int(size)))
        offset += int(size)
    if len(rows) != count or offset != video.stat().st_size:
        raise ValueError(f"{role}: incomplete video or timestamp index; inspect {log}")
    with (folder / f"{role}.csv").open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["sequence", "exposure_monotonic_us", "offset", "bytes"])
        writer.writerows(rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--frames", type=int, default=600)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error("--frames must be positive")
    args.folder.mkdir(parents=True, exist_ok=False)
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = [pool.submit(record, role, args.folder, args.frames) for role in ("A", "B")]
        for job in jobs:
            job.result()
