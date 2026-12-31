"""The 3D line-collection helper on Matplotlib with and without ``autolim``."""

from __future__ import annotations

import importlib.util
import unittest
from unittest import mock

import numpy as np

from sim_py.mpl_compat import add_line_collection3d

SEGMENTS = [np.array([[0.0, 0.0, 0.0], [2.0, 1.0, 0.0]]),
            np.array([[-3.0, 0.0, 1.0], [0.0, 4.0, 2.0], [1.0, 1.0, 5.0]])]


class TestAddLineCollection3d(unittest.TestCase):
    def _check(self, add) -> None:
        ax = mock.Mock()
        ax.has_data.return_value = False
        ax.add_collection3d = add
        collection = object()
        self.assertIs(add_line_collection3d(ax, collection, SEGMENTS), collection)
        x, y, z = ax.auto_scale_xyz.call_args.args
        self.assertEqual((x.min(), x.max(), y.max(), z.max()), (-3.0, 2.0, 4.0, 5.0))

    def test_old_signature_is_not_passed_autolim(self) -> None:
        seen = []

        def add_collection3d(col, zs=0, zdir="z"):      # Matplotlib 3.6
            seen.append(col)

        self._check(add_collection3d)
        self.assertEqual(len(seen), 1)

    def test_new_signature_has_its_autoscale_turned_off(self) -> None:
        seen = []

        def add_collection3d(col, zs=0, zdir="z", autolim=True):
            seen.append(autolim)

        self._check(add_collection3d)
        self.assertEqual(seen, [False])

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "needs matplotlib")
    def test_the_installed_matplotlib_covers_every_point(self) -> None:
        from matplotlib.figure import Figure
        from mpl_toolkits.mplot3d.art3d import Line3DCollection

        ax = Figure().add_subplot(projection="3d")
        add_line_collection3d(ax, Line3DCollection(SEGMENTS), SEGMENTS)
        for (lo, hi), (want_lo, want_hi) in zip(
                (ax.get_xlim3d(), ax.get_ylim3d(), ax.get_zlim3d()), ((-3, 2), (0, 4), (0, 5))):
            self.assertLessEqual(lo, want_lo)
            self.assertGreaterEqual(hi, want_hi)


if __name__ == "__main__":
    unittest.main()
