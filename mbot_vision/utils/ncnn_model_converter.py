"""Export best.pt in the current directory for NCNN inference on the Raspberry Pi."""

from ultralytics import YOLO

model = YOLO("best.pt")

model.export(format="ncnn")
