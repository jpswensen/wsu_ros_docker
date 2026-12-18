"""find_sphere_centers and its connected-component path on synthetic discs with known centers."""
import cv2
import numpy as np
import pytest
from ME583_Helpers_F25 import cc_centers, find_sphere_centers, object_mask

pytestmark = pytest.mark.unit

CENTERS = np.array([(60, 60), (160, 70), (250, 60), (80, 170), (200, 180)], dtype=float)
RADIUS = 9
SCENES = {'bright-on-dark': (20, 220), 'dark-on-bright': (200, 30)}  # (background, disc) gray levels


def _discs(background, disc):
    img = np.full((240, 320, 3), background, np.uint8)
    for x, y in CENTERS:
        cv2.circle(img, (int(x), int(y)), RADIUS, (disc, disc, disc), -1)
    return img


def _assert_each_center_found(found):
    assert len(found) == len(CENTERS)
    for c in CENTERS:
        assert np.linalg.norm(found - c, axis=1).min() <= 1.5


@pytest.mark.parametrize('scene', SCENES)
def test_merged_result_finds_each_disc(scene):
    _assert_each_center_found(find_sphere_centers(_discs(*SCENES[scene])))


@pytest.mark.parametrize('scene', SCENES)
def test_connected_component_path_alone_finds_each_disc(scene):
    gray_blur = cv2.GaussianBlur(cv2.cvtColor(_discs(*SCENES[scene]), cv2.COLOR_BGR2GRAY), (5, 5), 0)
    _assert_each_center_found(np.array(cc_centers(object_mask(gray_blur)), dtype=float))


def test_blank_image_has_no_centers():
    assert find_sphere_centers(np.zeros((120, 160, 3), np.uint8)).shape == (0, 2)
