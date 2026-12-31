"""Camera settings and physical target dimensions for the MBot."""

CAMERA_CONFIG = {"camera_id": 0, "image_width": 1280, "image_height": 720, "fps": 20}

TAG_CONFIG = {
    "tag_size": 54,  # mm
    "small_tag_size": 10.8,  # mm
    "tag_family": "tagCustom48h12",
    "skip_frames": 5,  # Frames between detector updates
}

CONE_CONFIG = {
    "cone_base_radius": 40,  # mm
    "cone_height": 80,  # mm
    "skip_frames": 5,  # Frames between detector updates
    "conf_thres": 0.8,  # Minimum confidence for LCM output
}
