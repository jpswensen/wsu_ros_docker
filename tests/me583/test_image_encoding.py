"""image_msg_to_bgr: every supported encoding becomes an owned (H, W, 3) uint8 BGR array."""
import numpy as np
import pytest
from ME583_Helpers_F25 import image_msg_to_bgr
from sensor_msgs.msg import Image

pytestmark = pytest.mark.unit

# 2x2 source pixels; channel values are distinct so any channel-order mistake shows up.
RGB = np.array([[[10, 20, 30], [40, 50, 60]],
                [[70, 80, 90], [100, 110, 120]]], np.uint8)
GRAY = np.array([[5, 60], [130, 250]], np.uint8)


def _msg(encoding, pixels, step=None):
    h, w = pixels.shape[:2]
    channels = 1 if pixels.ndim == 2 else pixels.shape[2]
    data = pixels.tobytes()
    if step is not None:
        pad = step - w * channels
        rows = [pixels[r].tobytes() + b'\xff' * pad for r in range(h)]
        data = b''.join(rows)
    else:
        step = w * channels
    return Image(height=h, width=w, encoding=encoding, step=step, data=data)


def test_rgb8_is_reversed_to_bgr():
    out = image_msg_to_bgr(_msg('rgb8', RGB))
    np.testing.assert_array_equal(out, RGB[..., ::-1])


def test_bgr8_is_passed_through():
    out = image_msg_to_bgr(_msg('bgr8', RGB[..., ::-1].copy()))
    np.testing.assert_array_equal(out, RGB[..., ::-1])


def test_rgba8_drops_alpha_and_reverses_to_bgr():
    rgba = np.dstack([RGB, np.full((2, 2), 200, np.uint8)])
    out = image_msg_to_bgr(_msg('rgba8', rgba))
    np.testing.assert_array_equal(out, RGB[..., ::-1])


def test_bgra8_drops_alpha():
    bgra = np.dstack([RGB[..., ::-1], np.full((2, 2), 200, np.uint8)])
    out = image_msg_to_bgr(_msg('bgra8', bgra))
    np.testing.assert_array_equal(out, RGB[..., ::-1])


def test_mono8_is_replicated_to_three_channels():
    out = image_msg_to_bgr(_msg('mono8', GRAY))
    np.testing.assert_array_equal(out, np.dstack([GRAY, GRAY, GRAY]))


def test_padded_rows_are_excluded():
    out = image_msg_to_bgr(_msg('rgb8', RGB, step=2 * 3 + 5))
    np.testing.assert_array_equal(out, RGB[..., ::-1])


def test_output_owns_its_memory():
    msg = _msg('bgr8', RGB)
    out = image_msg_to_bgr(msg)
    assert out.flags.writeable and out.flags.c_contiguous
    assert not np.shares_memory(out, np.frombuffer(bytes(msg.data), np.uint8))


def test_unsupported_encoding_raises():
    msg = Image(height=2, width=2, encoding='16UC1', step=4, data=bytes(8))
    with pytest.raises(ValueError):
        image_msg_to_bgr(msg)


def test_truncated_buffer_raises():
    msg = Image(height=2, width=2, encoding='rgb8', step=6, data=bytes(5))
    with pytest.raises(ValueError):
        image_msg_to_bgr(msg)
