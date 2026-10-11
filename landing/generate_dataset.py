#!/usr/bin/env python3
"""Generates a synthetic YOLO dataset for the red square landing pad.

The images look like the downward camera of x500_mono_cam_down over the
landing_test world: a grey ground seen from 1-12 m, flat shapes on it, a
small camera tilt (the drone sways in the wind), shadows, blur and noise.

One class: 0 = red_square. Distractors are not labeled: red circles,
triangles and rectangles, and squares of other colors. So the model must
learn shape AND color.

Usage:
  python landing/generate_dataset.py --out landing/dataset --train 6000 --val 1000
"""
import argparse
import math
import multiprocessing
import os
import random

import cv2
import numpy as np

W, H = 640, 480                      # half of the 1280x960 SITL camera
FOCAL = (W / 2) / math.tan(1.74 / 2)  # same horizontal FOV as mono_cam

RED_BGR = (20, 20, 217)  # world material 0.85 0.08 0.08 (RGB) in BGR
OTHER_COLORS = [
    (204, 51, 26), (26, 153, 26), (26, 204, 230), (26, 128, 242),
    (77, 77, 77), (240, 240, 240), (153, 26, 128), (180, 105, 255),
]


def soft_ellipse_mask(center, axes, angle, sigma):
    """Soft-edged ellipse (0..1). It is drawn and blurred at 1/4 resolution
    and scaled up: a Gaussian with sigma up to 30 px on the full image was
    the slowest part of the generator, and the result looks the same."""
    k = 4
    mask = np.zeros((H // k, W // k), np.float32)
    cv2.ellipse(mask, (center[0] // k, center[1] // k), (max(axes[0] // k, 1), max(axes[1] // k, 1)),
                angle, 0, 360, 1.0, -1)
    mask = cv2.GaussianBlur(mask, (0, 0), max(sigma / k, 0.5))
    return cv2.resize(mask, (W, H), interpolation=cv2.INTER_LINEAR)


def jitter_color(bgr, amount=25):
    return tuple(int(np.clip(c + random.uniform(-amount, amount), 0, 255)) for c in bgr)


def background():
    base = random.uniform(120, 230)
    img = np.full((H, W, 3), base, np.float32)
    # Large, soft lighting gradient.
    gx, gy = np.meshgrid(np.linspace(-1, 1, W), np.linspace(-1, 1, H))
    a = random.uniform(0, 2 * math.pi)
    img += (np.cos(a) * gx + np.sin(a) * gy)[..., None] * random.uniform(0, 25)
    # Slight color tint.
    img += np.array([random.uniform(-8, 8) for _ in range(3)], np.float32)
    # Grey patches (dirt / texture on the ground).
    for _ in range(random.randint(0, 6)):
        c = random.uniform(-40, 40)
        center = (random.randint(0, W), random.randint(0, H))
        axes = (random.randint(10, 200), random.randint(10, 200))
        mask = soft_ellipse_mask(center, axes, random.uniform(0, 180), random.uniform(5, 30))
        img += mask[..., None] * c
    return img


def ground_to_image(points_m, altitude, tilt):
    """Projects ground points (m, relative to the point under the camera) to
    pixels with a pinhole camera that looks down, tilted by small angles."""
    rx, ry, yaw = tilt
    rot = cv2.Rodrigues(np.array([rx, ry, yaw]))[0]
    cam = (rot @ np.c_[points_m, np.zeros(len(points_m))].T).T
    z = altitude - cam[:, 2]
    u = W / 2 + FOCAL * cam[:, 0] / z
    v = H / 2 + FOCAL * cam[:, 1] / z
    return np.c_[u, v]


def shape_outline(kind, size):
    s = size / 2
    if kind == "square":
        return np.array([[-s, -s], [s, -s], [s, s], [-s, s]])
    if kind == "rectangle":
        r = random.uniform(1.6, 4.0)
        return np.array([[-s * r, -s / r], [s * r, -s / r], [s * r, s / r], [-s * r, s / r]])
    if kind == "triangle":
        return np.array([[s, -s], [s, s], [-s * 1.2, 0]])
    if kind == "circle":
        t = np.linspace(0, 2 * math.pi, 48, endpoint=False)
        return np.c_[np.cos(t), np.sin(t)] * s
    raise ValueError(kind)


def rotate(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return points @ np.array([[c, s], [-s, c]])


def place_objects():
    """Returns a list of (kind, color, outline in ground meters, is_target)."""
    objects = []
    n_targets = random.choices([0, 1, 2, 3], weights=[2, 6, 2, 1])[0]
    n_distractors = random.choices([0, 1, 2, 3, 4], weights=[2, 3, 3, 2, 1])[0]
    for i in range(n_targets + n_distractors):
        target = i < n_targets
        if target:
            kind, color = "square", jitter_color(RED_BGR, 20)
        elif random.random() < 0.6:
            kind = random.choice(["circle", "triangle", "rectangle"])
            color = jitter_color(RED_BGR, 20)
        else:
            kind, color = "square", jitter_color(random.choice(OTHER_COLORS), 20)
        size = random.uniform(1.0, 1.5) if kind == "square" else random.uniform(0.8, 1.5)
        outline = rotate(shape_outline(kind, size), random.uniform(0, math.pi))
        objects.append((kind, color, outline, target))
    return objects


def make_sample():
    img = background()
    altitude = random.uniform(1.2, 12.0)
    tilt = (random.gauss(0, 0.08), random.gauss(0, 0.08), random.uniform(0, 2 * math.pi))
    half_w = altitude * W / (2 * FOCAL)
    half_h = altitude * H / (2 * FOCAL)
    labels = []
    placed = []
    for kind, color, outline, target in place_objects():
        for _ in range(20):  # do not overlap objects
            c = np.array([random.uniform(-half_w * 1.1, half_w * 1.1),
                          random.uniform(-half_h * 1.1, half_h * 1.1)])
            if all(np.linalg.norm(c - p) > 1.8 for p in placed):
                break
        placed.append(c)
        pts = ground_to_image(outline + c, altitude, tilt)
        shade = random.uniform(0.75, 1.15)
        col = tuple(int(np.clip(v * shade, 0, 255)) for v in color)
        poly = np.round(pts * 8).astype(np.int32)  # 3 bits subpixel
        cv2.fillPoly(img, [poly], col, lineType=cv2.LINE_AA, shift=3)
        if target:
            x0, y0 = pts.min(0)
            x1, y1 = pts.max(0)
            cx0, cy0, cx1, cy1 = max(x0, 0), max(y0, 0), min(x1, W), min(y1, H)
            full = (x1 - x0) * (y1 - y0)
            visible = max(cx1 - cx0, 0) * max(cy1 - cy0, 0)
            if full > 0 and visible / full > 0.35 and (cx1 - cx0) > 4 and (cy1 - cy0) > 4:
                labels.append(((cx0 + cx1) / 2 / W, (cy0 + cy1) / 2 / H,
                               (cx1 - cx0) / W, (cy1 - cy0) / H))
    # Soft shadows (also the drone's own shadow).
    for _ in range(random.randint(0, 2)):
        mask = soft_ellipse_mask(
            (random.randint(0, W), random.randint(0, H)),
            (random.randint(15, 120), random.randint(15, 120)),
            random.uniform(0, 180), random.uniform(2, 15))
        img *= 1 - mask[..., None] * random.uniform(0.2, 0.5)
    # Global brightness, blur, motion blur, noise.
    img *= random.uniform(0.7, 1.25)
    if random.random() < 0.5:
        img = cv2.GaussianBlur(img, (0, 0), random.uniform(0.3, 1.5))
    if random.random() < 0.3:
        k = random.randint(3, 9)
        kernel = np.zeros((k, k), np.float32)
        kernel[k // 2, :] = 1.0 / k
        rot = cv2.getRotationMatrix2D((k / 2 - 0.5, k / 2 - 0.5), random.uniform(0, 180), 1)
        kernel = cv2.warpAffine(kernel, rot, (k, k))
        img = cv2.filter2D(img, -1, kernel / max(kernel.sum(), 1e-6))
    img += np.random.standard_normal(img.shape).astype(np.float32) * random.uniform(0, 6)
    return np.clip(img, 0, 255).astype(np.uint8), labels


def write_sample(job):
    """One image + label file. The random state depends only on (seed, i), so
    the dataset is the same for any number of worker processes."""
    img_dir, lbl_dir, seed, i = job
    random.seed(seed * 1_000_003 + i)
    np.random.seed((seed * 1_000_003 + i) % 2**32)
    cv2.setNumThreads(1)  # one process per core; no thread oversubscription
    img, labels = make_sample()
    cv2.imwrite(os.path.join(img_dir, f"{i:06d}.jpg"), img,
                [cv2.IMWRITE_JPEG_QUALITY, random.randint(70, 95)])
    with open(os.path.join(lbl_dir, f"{i:06d}.txt"), "w") as f:
        for cx, cy, w, h in labels:
            f.write(f"0 {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n")
    return len(labels)


def write_split(out, split, count, seed, workers):
    img_dir = os.path.join(out, "images", split)
    lbl_dir = os.path.join(out, "labels", split)
    os.makedirs(img_dir, exist_ok=True)
    os.makedirs(lbl_dir, exist_ok=True)
    jobs = [(img_dir, lbl_dir, seed, i) for i in range(count)]
    with multiprocessing.Pool(workers) as pool:
        n_boxes = sum(pool.imap_unordered(write_sample, jobs, chunksize=16))
    print(f"{split}: {count} images, {n_boxes} red squares")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "dataset"))
    parser.add_argument("--train", type=int, default=6000)
    parser.add_argument("--val", type=int, default=1000)
    parser.add_argument("--workers", type=int, default=max(os.cpu_count() - 2, 1))
    args = parser.parse_args()
    out = os.path.abspath(args.out)
    write_split(out, "train", args.train, seed=1, workers=args.workers)
    write_split(out, "val", args.val, seed=2, workers=args.workers)
    with open(os.path.join(out, "data.yaml"), "w") as f:
        f.write(f"path: {out}\ntrain: images/train\nval: images/val\nnames:\n  0: red_square\n")
    print(f"Dataset: {out}/data.yaml")


if __name__ == "__main__":
    main()
