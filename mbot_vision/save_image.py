"""Serve the camera preview and save numbered JPEGs for calibration."""

from flask import Flask, Response, render_template, request, jsonify
import cv2
import os

from utils.utils import register_signal_handlers
from utils.config import CAMERA_CONFIG
from camera.camera import Camera


class CameraWithSave(Camera):
    def __init__(self, camera_id, width, height, fps):
        super().__init__(camera_id, width, height, fps)
        self.image_count = 0

    def save_frame(self, save_path):
        """Capture one frame and pass it to OpenCV for writing."""
        frame = self.capture_frame()
        if frame is not None:
            cv2.imwrite(save_path, frame)
            return True
        return False


app = Flask(__name__)


@app.route("/")
def video_page():
    return render_template("image_save_page.html")


@app.route("/video")
def video():
    return Response(camera.generate_frames(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/save-image", methods=["POST"])
def save_image():
    camera.image_count += 1
    save_path = f"images/image{camera.image_count}.jpg"
    if camera.save_frame(save_path):
        return jsonify({"message": "Image saved successfully", "path": save_path}), 200
    else:
        return jsonify({"message": "Failed to capture image"}), 500


if __name__ == "__main__":
    config = CAMERA_CONFIG
    camera_id = config["camera_id"]
    image_width = config["image_width"]
    image_height = config["image_height"]
    fps = config["fps"]

    camera = CameraWithSave(camera_id, image_width, image_height, fps)
    register_signal_handlers(camera.cleanup)
    app.run(host="0.0.0.0", port=5001, threaded=True)
