"""Host-side tests for OCR filtering, box drawing and stability voting."""

import sys
import types
import unittest


fake_image_module = types.SimpleNamespace(
    COLOR_RED="red",
    COLOR_GREEN="green",
    COLOR_BLUE="blue",
)
fake_maix = types.ModuleType("maix")
fake_maix.app = types.SimpleNamespace()
fake_maix.camera = types.SimpleNamespace()
fake_maix.display = types.SimpleNamespace()
fake_maix.image = fake_image_module
fake_maix.nn = types.SimpleNamespace()
fake_maix.pinmap = types.SimpleNamespace()
fake_maix.sys = types.SimpleNamespace(device_id=lambda: "maixcam")
fake_maix.time = types.SimpleNamespace()
fake_maix.uart = types.SimpleNamespace()
sys.modules.setdefault("maix", fake_maix)

import main as vision_main


class FakeBox:
    def __init__(self, points):
        self._points = points

    def to_list(self):
        return list(self._points)


class FakeObject:
    def __init__(self, text, score, points=None):
        self._text = text
        self.score = score
        self.box = FakeBox(
            points or [20, 30, 80, 30, 80, 110, 20, 110]
        )

    def char_str(self):
        return self._text


class FakeImage:
    def __init__(self):
        self.rectangles = []
        self.keypoints = []
        self.strings = []
        self.crosses = []

    def draw_rect(self, *args, **kwargs):
        self.rectangles.append((args, kwargs))

    def draw_keypoints(self, *args, **kwargs):
        self.keypoints.append((args, kwargs))

    def draw_string(self, *args, **kwargs):
        self.strings.append((args, kwargs))

    def draw_cross(self, *args, **kwargs):
        self.crosses.append((args, kwargs))


class VisionLogicTests(unittest.TestCase):
    def test_valid_digit_is_boxed_and_selected(self):
        img = FakeImage()
        best = vision_main.choose_best_digit(
            [FakeObject("4", 0.92)], 0, img
        )

        self.assertEqual(best["digit"], 4)
        self.assertEqual(best["score_milli"], 920)
        self.assertEqual(best["center_x"], 50)
        self.assertTrue(img.rectangles)
        self.assertTrue(img.keypoints)
        self.assertTrue(img.crosses)

    def test_low_score_still_draws_raw_box_but_is_not_selected(self):
        img = FakeImage()
        best = vision_main.choose_best_digit(
            [FakeObject("6", vision_main.MIN_DIGIT_SCORE - 0.01)],
            0,
            img,
        )

        self.assertIsNone(best)
        self.assertTrue(img.rectangles)
        self.assertEqual(img.rectangles[0][0][4], "red")

    def test_target_filter_ignores_other_digit(self):
        img = FakeImage()
        best = vision_main.choose_best_digit(
            [FakeObject("3", 0.95), FakeObject("7", 0.80)],
            7,
            img,
        )
        self.assertEqual(best["digit"], 7)

    def test_three_frames_are_required_for_stable_digit(self):
        state = {
            "candidate_digit": 0,
            "candidate_count": 0,
            "change_count": 0,
            "stable_digit": 0,
            "stable_score_milli": 0,
            "stable_x": -1,
            "stable_y": -1,
        }
        best = {
            "digit": 2,
            "score_milli": 900,
            "center_x": 100,
            "center_y": 120,
        }

        vision_main.update_stability(state, best)
        vision_main.update_stability(state, best)
        self.assertEqual(state["stable_digit"], 0)
        vision_main.update_stability(state, best)
        self.assertEqual(state["stable_digit"], 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
