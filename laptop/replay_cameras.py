"""Export a side-by-side MP4 on the common Pi exposure timeline."""
import argparse
import csv
from contextlib import ExitStack
from pathlib import Path

import cv2
import numpy as np


def export(folder, target):
    if target.exists():
        raise FileExistsError(target)
    with ExitStack() as stack:
        streams = []
        for role in ("A", "B"):
            with (folder / f"{role}.csv").open() as index:
                rows = [tuple(map(int, row)) for row in list(csv.reader(index))[1:]]
            handle = stack.enter_context((folder / f"{role}.mjpg").open("rb"))
            streams.append((rows, handle))
        writer = cv2.VideoWriter(str(target), cv2.VideoWriter_fourcc(*"mp4v"), 30, (1280, 360))
        if not writer.isOpened():
            raise RuntimeError("Cannot open MP4 output")
        stack.callback(writer.release)
        start = min(rows[0][1] for rows, _ in streams)
        end = max(rows[-1][1] for rows, _ in streams)
        next_row = [0, 0]
        images = [np.zeros((360, 640, 3), np.uint8) for _ in streams]
        for tick in range((end - start) * 30 // 1000000 + 2):
            now = start + tick * 1000000 // 30
            for i, (rows, handle) in enumerate(streams):
                while next_row[i] < len(rows) and rows[next_row[i]][1] <= now:
                    seq, stamp, offset, size = rows[next_row[i]]
                    handle.seek(offset)
                    data = handle.read(size)
                    frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                    label = f"{'AB'[i]}  #{seq}  {(stamp-start)/1e6:.3f}s"
                    if frame is None and data.startswith(b"\xff\xd8") and b"\xff\xd9" not in data:
                        frame = cv2.imdecode(np.frombuffer(data + b"\xff\xd9", np.uint8), cv2.IMREAD_COLOR)
                        if frame is not None:
                            label += "  PARTIAL JPEG"
                            print(label)
                    if frame is None or frame.shape[:2] != (720, 1280):
                        images[i] = np.zeros((360, 640, 3), np.uint8)
                        label += "  DECODE ERROR"
                        print(label)
                    else:
                        images[i] = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
                    cv2.putText(images[i], label, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 255, 0), 2)
                    next_row[i] += 1
            writer.write(np.hstack(images))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    export(args.folder, args.output)
