"""Capture frames from the mounted CSI camera for processing and MJPEG streaming."""

from picamera2 import Picamera2
import libcamera
import logging
import cv2

logging.basicConfig(
    level=logging.INFO,  # Set to DEBUG for more verbosity during development
    format="%(asctime)s - %(levelname)s - %(message)s",
)


class Camera:
    """Provide an RGB preview and a frame-processing hook for annotated streams."""

    def __init__(self, camera_id, width, height, fps=None):
        """Configure the frame size, camera orientation and optional frame rate."""
        logging.info("Initializing camera...")
        self.cap = Picamera2(camera_id)
        config = self.cap.create_preview_configuration(
            main={"size": (width, height), "format": "RGB888"}
        )
        if fps:
            # Picamera2 expects frame intervals in microseconds.
            frame_duration = int((1.0 / fps) * 1e6)
            config["controls"] = {"FrameDurationLimits": (frame_duration, frame_duration)}
        config["transform"] = libcamera.Transform(hflip=1, vflip=1)
        self.cap.align_configuration(config)
        self.cap.configure(config)
        self.cap.start()
        self.running = True
        logging.info("Camera initialized.")

    def capture_frame(self):
        """Read one frame as a NumPy array."""
        return self.cap.capture_array()

    def generate_frames(self):
        """Yield JPEG frames with the multipart boundary expected by Flask."""
        while self.running:
            frame = self.capture_frame()

            frame = self.process_frame(frame)

            ret, buffer = cv2.imencode(".jpg", frame)
            frame = buffer.tobytes()
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n")

    def process_frame(self, frame):
        """Override this hook to annotate a frame before JPEG encoding."""
        return frame

    def cleanup(self):
        """Stop streaming and close the camera."""
        self.running = False
        if self.cap:
            logging.info("Releasing camera resources")
            self.cap.close()
            self.cap = None
