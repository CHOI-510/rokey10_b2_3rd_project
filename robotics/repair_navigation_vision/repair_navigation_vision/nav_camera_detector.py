"""Publish D455 person/car detections and an rqt image, without navigation outputs."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from .person_detector import PersonDetector, main as run_detector


def default_weights():
    source_package = Path(__file__).resolve().parents[1]
    if not (source_package / "package.xml").is_file():
        source_package = Path(get_package_share_directory("repair_navigation_vision"))
    return str(source_package / "models" / "nav_yolo11n.pt")


class NavCameraDetector(PersonDetector):
    @property
    def default_model_path(self):
        return default_weights()

    node_name = "nav_camera_detector"
    camera_stream = "nav_cam"
    detections_topic = "detections"
    debug_topic = "annotated"
    classes = {0: ("person", (0, 255, 0)), 2: ("car", (255, 0, 0))}
    reliable_debug = True


def main(args=None):
    return run_detector(args, detector=NavCameraDetector)


if __name__ == "__main__":
    raise SystemExit(main())
