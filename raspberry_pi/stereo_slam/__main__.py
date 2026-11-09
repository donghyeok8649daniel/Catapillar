"""Run from the repository root with python -m raspberry_pi.stereo_slam."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from .config import load_config


def main(argv=None):
    parser = argparse.ArgumentParser(description="Stereo cameras + IMU / ORB-SLAM3 console")
    commands = parser.add_subparsers(dest="command", required=True)
    ui = commands.add_parser("serve", help="Run the local web console")
    ui.add_argument("--config")
    ui.add_argument("--demo", action="store_true")
    ui.add_argument("--host", default="127.0.0.1")
    ui.add_argument("--port", type=int, default=8890)
    ui.add_argument("--seconds", type=float, default=0)
    capture = commands.add_parser("capture", help="Pi stereo/MPU6050 capture")
    capture.add_argument("--config")
    capture.add_argument("--to", help="HTTP(S) SLAM server URL")
    capture.add_argument("--record", help="Parent directory for a new EuRoC recording")
    capture.add_argument("--duration", type=float, default=0)
    replay = commands.add_parser("replay", help="Send a EuRoC-layout recording")
    replay.add_argument("dataset")
    replay.add_argument("--to", required=True)
    replay.add_argument("--fast", action="store_true", help="Skip replay pacing; UI stress testing")
    stereo = commands.add_parser("calibrate-stereo", help="Estimate two pinhole cameras from a chessboard recording")
    stereo.add_argument("dataset")
    stereo.add_argument("--out", required=True)
    stereo.add_argument("--columns", type=int, default=9, help="Inner corner columns")
    stereo.add_argument("--rows", type=int, default=6, help="Inner corner rows")
    stereo.add_argument("--square-m", type=float, required=True)
    imu = commands.add_parser("imu-static", help="Inspect stationary IMU bias and sample timing")
    imu.add_argument("dataset")
    imu.add_argument("--out", required=True)
    prepare = commands.add_parser("prepare-orb", help="Validate a completed rig calibration and write ORB settings")
    prepare.add_argument("calibration")
    prepare.add_argument("--out", required=True)
    prepare.add_argument("--fps", type=int, default=15)
    kalibr = commands.add_parser("import-kalibr", help="Convert a Kalibr stereo/IMU calibration")
    kalibr.add_argument("camchain")
    kalibr.add_argument("imu_config")
    kalibr.add_argument("--out", required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == "serve":
            from .server import serve
            if not 0 <= args.port <= 65535 or not math.isfinite(args.seconds) or args.seconds < 0:
                raise ValueError("Invalid port/seconds")
            serve(load_config(args.config), args.host, args.port, args.demo, args.seconds)
        elif args.command == "capture":
            from .acquisition import Acquisition
            from .dataset import DatasetWriter
            from .transport import send_packets
            if not (args.to or args.record) or not math.isfinite(args.duration) or args.duration < 0:
                raise ValueError("Select --to and/or --record with finite nonnegative --duration")
            source = Acquisition(load_config(args.config))
            writer = DatasetWriter(args.record) if args.record else None
            packets = source.packets()
            started = time.perf_counter()

            def selected():
                for packet in packets:
                    if args.duration and time.perf_counter()-started >= args.duration:
                        break
                    if writer:
                        writer.write(packet)
                    yield packet

            try:
                if writer:
                    print(f"Recording {writer.path}", flush=True)
                if args.to:
                    send_packets(args.to, selected(), source.stop)
                else:
                    for packet in selected():
                        if packet.seq % 15 == 0:
                            print(f"pair={packet.seq} skew={packet.skew_ms:.2f}ms timestamp=host_read_midpoint", flush=True)
            finally:
                source.stop.set()
                packets.close()
                if writer:
                    writer.close()
        elif args.command == "replay":
            from .dataset import replay_packets
            from .transport import send_packets
            send_packets(args.to, replay_packets(args.dataset), realtime=not args.fast)
        elif args.command == "calibrate-stereo":
            from .calibration import calibrate_stereo
            result = calibrate_stereo(args.dataset, args.out, args.columns, args.rows, args.square_m)
            print(f"Saved {args.out}; stereo RMS {result['stereo_rms_px']:.3f}px; verification/extrinsics remain to complete")
        elif args.command == "imu-static":
            from .calibration import imu_static
            print(json.dumps(imu_static(args.dataset, args.out), indent=2))
        elif args.command == "prepare-orb":
            from .calibration import Calibration
            if not 1 <= args.fps <= 60:
                raise ValueError("fps must be 1..60")
            with Path(args.out).open("x", encoding="utf-8") as stream:
                stream.write(Calibration.load(args.calibration).orb_settings(args.fps))
        elif args.command == "import-kalibr":
            from .kalibr import import_kalibr
            import_kalibr(args.camchain, args.imu_config, args.out)
            print(f"Saved {args.out}; review the calibration report and complete verified flags")
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError, ImportError, KeyError) as exc:
        print(f"Stereo SLAM error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
