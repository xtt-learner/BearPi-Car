"""Bounded reconstruction recovery selection; no GPU or image inference."""
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import reconstruct_scene as module


def model(views, points, error=.5):
    return SimpleNamespace(num_reg_images=lambda: views, num_points3D=lambda: points,
                           compute_mean_reprojection_error=lambda: error)


class Recovery(unittest.TestCase):
    def select(self, base, retry, count, marker_names=None):
        self.assertTrue(hasattr(module, "select_sparse_reconstruction"))
        calls = []
        def mapping(*args, **kwargs):
            calls.append(kwargs["options"].mapper.init_min_tri_angle)
            return retry
        colmap = SimpleNamespace(incremental_mapping=mapping,
                                 IncrementalPipelineOptions=lambda **kw: SimpleNamespace(mapper=SimpleNamespace()))
        with TemporaryDirectory() as folder:
            result = module.select_sparse_reconstruction(colmap, "db", "photos", Path(folder), base, count, 4, marker_names)
        return result, calls

    def test_complete_model_is_not_retried(self):
        good = model(7, 100)
        result, calls = self.select({0: good}, {}, 7)
        self.assertIs(result[1], good)
        self.assertFalse(calls)

    def test_more_registered_views_win_after_bounded_retry(self):
        recovered = model(5, 376)
        result, calls = self.select({0: model(3, 124)}, {0: recovered}, 7)
        self.assertIs(result[1], recovered)
        self.assertTrue(result[0].as_posix().endswith("retry_angle8/0"))
        self.assertEqual(calls, [8.])

    def test_bad_error_or_fewer_views_cannot_replace_current_model(self):
        base = model(3, 124)
        for bad in (model(7, 800, 5.), model(2, 800), model(7, 800, float("nan"))):
            result, _ = self.select({0: base}, {0: bad}, 7)
            self.assertIs(result[1], base)

    def test_retry_can_recover_missing_default_model(self):
        recovered = model(3, 100)
        result, calls = self.select({}, {0: recovered}, 7)
        self.assertIs(result[1], recovered)
        self.assertEqual(calls, [8.])

    def test_more_views_cannot_discard_two_view_car_localization(self):
        base, retry = model(3, 124), model(5, 376)
        base.images = {i: SimpleNamespace(name=n) for i, n in enumerate(("1", "2", "3"))}
        retry.images = {i: SimpleNamespace(name=n) for i, n in enumerate(("3", "4", "5", "6", "7"))}
        result, _ = self.select({0: base}, {0: retry}, 7, {"1", "2", "3"})
        self.assertIs(result[1], base)


if __name__ == "__main__":
    unittest.main()
