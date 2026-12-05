"""Full-object highlight regression: sparse label points cannot define the silhouette."""
import importlib.util
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import numpy as np
from PIL import Image, ImageDraw
from scipy.spatial import ConvexHull


class MaskOutline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1] / "tools/gs_mask_outline.py"
        assert path.is_file(), "Dense GS mask-based highlighting has not been implemented"
        spec = importlib.util.spec_from_file_location("gs_mask_outline", path)
        cls.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.module)

    def test_highlight_recovers_whole_body_beyond_sparse_label_patch(self):
        camera = SimpleNamespace(width=200, height=200,
                                 img_from_cam=lambda xy: np.asarray(xy) * 100 + 100,
                                 cam_from_img=lambda xy: (np.asarray(xy) - 100) / 100)
        coordinates = np.linspace(-1, 1, 7)
        points = np.array([[x, y, z] for x in coordinates for y in coordinates for z in (4.5, 5.5)])
        seeds = np.array([[-.1, -.5, 4.5], [.1, -.5, 4.5], [0, -.3, 4.5]])
        views = []
        for x in (-2, 0, 2):
            matrix = np.column_stack([np.eye(3), [-x, 0, 0]])
            local = points @ matrix[:, :3].T + matrix[:, 3]
            pixels = camera.img_from_cam(local[:, :2] / local[:, 2, None])
            polygon = pixels[ConvexHull(pixels).vertices]
            image = Image.new("L", (200, 200))
            ImageDraw.Draw(image).polygon([tuple(p) for p in polygon], fill=255)
            views.append((camera, SimpleNamespace(matrix=lambda m=matrix: m), np.asarray(image)>0))
        candidates = np.vstack([points, [0, 0, -5], [8, 0, 5], [0, 8, 5]])
        selected = self.module.mask_consistent_points(candidates, seeds, views)
        self.assertGreater(len(selected), 30)
        self.assertGreater(np.ptp(selected[:, 1]), 1.7)
        self.assertLessEqual(np.abs(selected[:, 0]).max(), 1.01)
        self.assertTrue((selected[:, 2] > 0).all())

    def test_three_views_are_required_for_dense_highlight(self):
        with self.assertRaisesRegex(ValueError, "3"):
            self.module.mask_consistent_points(np.zeros((30, 3)), np.zeros((6, 3)), [])

    def test_brush_ply_fields_are_read_by_name(self):
        dtype = np.dtype([(name, '<f4') for name in ('opacity', 'z', 'x', 'y')])
        rows = np.zeros(2, dtype)
        rows['x'] = [1, 2]; rows['y'] = [3, 4]; rows['z'] = [5, 6]; rows['opacity'] = [1, -20]
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'gaussians.ply'
            with path.open('wb') as f:
                f.write(b'ply\nformat binary_little_endian 1.0\nelement vertex 2\n')
                for field in dtype.names:
                    f.write(('property float '+field+'\n').encode())
                f.write(b'end_header\n'); rows.tofile(f)
            result = self.module.read_gaussian_centers(path)
        self.assertTrue(np.allclose(result, [[1, 3, 5]]))


if __name__ == '__main__':
    unittest.main()
