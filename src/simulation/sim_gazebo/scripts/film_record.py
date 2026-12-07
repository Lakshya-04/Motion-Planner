#!/usr/bin/env python3
"""Records a time-lapse film of a Gazebo run from the colour camera (`rgb_camera:=true`, topic /rgb_camera/image).

    film_record.py OUT_BASE [--every S] [--max-frames N] [--timeout S] [--topic T]

Writes OUT_BASE.frames/00000.png, 00001.png, ... (one frame every S seconds of SIM time, taken from the image header
stamp, default 2 s) and OUT_BASE.json (frame list with sim stamps) on exit (SIGINT/SIGTERM/timeout/max frames).
rgb8 only; PNG written with zlib (capture_still.write_png), so the sim image needs no imaging library or ffmpeg.
Encode on a host that has ffmpeg: film_encode.py OUT_BASE.json --out run.mp4 --gif run.gif
"""
import argparse
import json
import os
import signal
import threading
import time

import numpy as np
import rclpy
from capture_still import write_png
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Film(Node):
    def __init__(self, topic, every, frames_dir, max_frames):
        super().__init__('film_record')
        self.every, self.dir, self.max_frames = every, frames_dir, max_frames
        self.frames, self.last = [], None
        self.done = threading.Event()
        self.create_subscription(Image, topic, self._on, qos_profile_sensor_data)

    def _on(self, m):
        if m.encoding != 'rgb8' or self.done.is_set():
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last is not None and t - self.last < self.every - 1e-6:
            return
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
        name = f'{len(self.frames):05d}.png'
        write_png(os.path.join(self.dir, name), img)
        self.frames.append({'file': name, 'sim_t': t})
        self.last = t
        if len(self.frames) >= self.max_frames:
            self.done.set()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_base')
    ap.add_argument('--every', type=float, default=2.0, help='sim seconds between frames')
    ap.add_argument('--max-frames', type=int, default=3000)
    ap.add_argument('--timeout', type=float, default=7200.0, help='wall seconds')
    ap.add_argument('--topic', default='/rgb_camera/image')
    args = ap.parse_args()
    frames_dir = args.out_base + '.frames'
    os.makedirs(frames_dir, exist_ok=True)
    rclpy.init()
    node = Film(args.topic, args.every, frames_dir, args.max_frames)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: node.done.set())
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    t0 = time.monotonic()
    while not node.done.is_set() and time.monotonic() - t0 < args.timeout:
        time.sleep(0.2)
    node.done.set()
    with open(args.out_base + '.json', 'w') as f:
        json.dump({'topic': args.topic, 'every_sim_s': args.every, 'frames_dir': os.path.basename(frames_dir),
                   'frames': node.frames}, f, indent=1)
    print(f'film_record: {len(node.frames)} frames in {frames_dir}', flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
