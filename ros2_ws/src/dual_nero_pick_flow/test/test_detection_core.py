import numpy as np

from dual_nero_pick_flow.detection_core import detect_hsv_blob


def _red_image_with_square(x: int, y: int, size: int = 40) -> np.ndarray:
    image = np.zeros((200, 200, 3), dtype=np.uint8)
    image[y:y + size, x:x + size] = (0, 0, 255)
    return image


def test_detects_red_blob_inside_zone() -> None:
    image = _red_image_with_square(80, 80)
    result = detect_hsv_blob(
        image,
        hsv_lower=[0, 100, 80],
        hsv_upper=[10, 255, 255],
        hsv_lower_2=[170, 100, 80],
        hsv_upper_2=[180, 255, 255],
        grasp_zone=[0.25, 0.25, 0.75, 0.75],
        min_area_ratio=0.005,
    )
    assert result.detected
    assert result.in_grasp_zone
    assert result.center_px is not None


def test_detects_blob_but_rejects_outside_zone() -> None:
    image = _red_image_with_square(5, 5)
    result = detect_hsv_blob(
        image,
        hsv_lower=[0, 100, 80],
        hsv_upper=[10, 255, 255],
        hsv_lower_2=[170, 100, 80],
        hsv_upper_2=[180, 255, 255],
        grasp_zone=[0.25, 0.25, 0.75, 0.75],
        min_area_ratio=0.005,
    )
    assert result.detected
    assert not result.in_grasp_zone


def test_blank_image_has_no_detection() -> None:
    image = np.zeros((200, 200, 3), dtype=np.uint8)
    result = detect_hsv_blob(
        image,
        hsv_lower=[0, 100, 80],
        hsv_upper=[10, 255, 255],
        grasp_zone=[0.25, 0.25, 0.75, 0.75],
        min_area_ratio=0.005,
    )
    assert not result.detected
