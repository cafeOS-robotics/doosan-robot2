"""Grab one small frame from the RealSense D455F colour node, rotated 180 deg.

The wrist camera is mounted upside down, so every snapshot is rotated 180
degrees by default. Frames are downscaled to keep them cheap to inspect.

usage: python3 wrist_snapshot.py OUT.jpg [width] [--top-only]
"""
import glob
import os
import sys

import cv2


def realsense_colour_nodes():
    nodes = []
    for path in sorted(glob.glob('/sys/class/video4linux/video*')):
        try:
            name = open(os.path.join(path, 'name')).read()
        except OSError:
            continue
        if 'RealSense' in name:
            nodes.append('/dev/' + os.path.basename(path))
    return nodes


def grab(width=320, top_only=False):
    for dev in realsense_colour_nodes():
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            continue
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        fourcc = int(cap.get(cv2.CAP_PROP_FOURCC)).to_bytes(4, 'little').decode(errors='replace')
        frame = None
        for _ in range(10):  # let auto exposure settle
            ok, f = cap.read()
            if ok:
                frame = f
        cap.release()
        if frame is None or fourcc != 'YUYV':  # YUYV node = RGB colour stream
            continue
        frame = cv2.rotate(frame, cv2.ROTATE_180)
        if top_only:  # after rotation the gripper sits in the bottom third
            h = frame.shape[0]
            frame = frame[h * 2 // 3:, :]
        scale = width / frame.shape[1]
        return cv2.resize(frame, (width, int(frame.shape[0] * scale)), interpolation=cv2.INTER_AREA)
    raise RuntimeError('No RealSense colour stream found')


if __name__ == '__main__':
    out = sys.argv[1]
    width = int(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2].isdigit() else 320
    img = grab(width, top_only='--top-only' in sys.argv)
    cv2.imwrite(out, img, [cv2.IMWRITE_JPEG_QUALITY, 70])
    print(out, img.shape)
