from __future__ import annotations

import argparse
import time

from pixhawk_control import PixhawkController, make_avoidance_waypoint
from vision import CameraStream, ObstacleDetector, choose_avoid_direction


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--connection", default="udp:127.0.0.1:14550")
    parser.add_argument("--camera", default=0)
    parser.add_argument("--model", default="yolov8n.pt")
    parser.add_argument(
        "--obstacle-classes",
        nargs="+",
        default=["person", "car", "truck", "bus", "bird"],
    )
    parser.add_argument("--cooldown", type=float, default=4.0)
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    autopilot = PixhawkController(args.connection)
    camera = CameraStream(args.camera)
    detector = ObstacleDetector(
        model_path=args.model,
        obstacle_classes=args.obstacle_classes,
        confidence_threshold=0.45,
    )

    print("Sistem hazır. Otonom döngü başladı...")
    last_avoidance_ts = 0.0

    try:
        while True:
            frame = camera.read()
            if frame is None:
                continue

            detections = detector.detect_obstacles(frame)
            if not detections:
                continue

            now = time.time()
            if now - last_avoidance_ts < args.cooldown:
                continue

            pos = autopilot.get_global_position()
            if pos is None:
                print("Telemetri alınamadı, kaçınma komutu gönderilemedi.")
                continue

            direction = choose_avoid_direction(detections)
            lat, lon, alt = make_avoidance_waypoint(
                position=pos,
                lateral_direction=direction,
                forward_m=90,
                lateral_m=55,
            )

            autopilot.send_guided_waypoint(lat, lon, alt)
            last_avoidance_ts = now

            print(
                f"Engel algılandı ({len(detections)} adet), geçici waypoint gönderildi: "
                f"lat={lat:.7f}, lon={lon:.7f}, alt={alt:.1f}"
            )

    finally:
        camera.release()


if __name__ == "__main__":
    main()
