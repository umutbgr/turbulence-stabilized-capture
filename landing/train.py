#!/usr/bin/env python3
"""Trains the red square detector (YOLO, 1 class) and copies the best
weights to landing/weights/red_square.pt.

Usage (YOLO venv):
  .venv-yolo/bin/python landing/train.py [--epochs 40] [--model yolo11n.pt]
"""
import argparse
import os
import shutil

from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=os.path.join(HERE, "dataset", "data.yaml"))
    ap.add_argument("--model", default="yolo11n.pt")
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--batch", type=int, default=32)
    args = ap.parse_args()

    model = YOLO(args.model)
    # Color is the key feature (red vs. other colors), so hue augmentation
    # stays very small; flips/rotations are fine (a square stays a square).
    result = model.train(
        data=args.data, epochs=args.epochs, imgsz=640, batch=args.batch,
        project=os.path.join(HERE, "runs"), name="red_square", exist_ok=True,
        hsv_h=0.005, hsv_s=0.3, hsv_v=0.3, degrees=45, flipud=0.5, fliplr=0.5,
        mosaic=1.0, workers=4, patience=15, plots=True)
    best = os.path.join(result.save_dir, "weights", "best.pt")
    os.makedirs(os.path.join(HERE, "weights"), exist_ok=True)
    shutil.copy(best, os.path.join(HERE, "weights", "red_square.pt"))
    print("Weights: landing/weights/red_square.pt")


if __name__ == "__main__":
    main()
