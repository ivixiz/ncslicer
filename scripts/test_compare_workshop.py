"""Verify the sparse support masks and the per-object contact comparison."""
import unittest

import numpy as np

from compare_workshop import contact_groups, length, outside_model


class OutsideModelTest(unittest.TestCase):
    def test_all_pairs_of_six_pixels(self):
        x = np.arange(6)
        masks = [(bits >> x) & 1 for bits in range(64)]
        runs = [np.flatnonzero(np.diff(mask, prepend=0, append=0)) for mask in masks]
        for material, edges in zip(masks, runs):
            for model, cut in zip(masks, runs):
                result = outside_model(edges, cut)
                expected = material & (1 - model)
                self.assertEqual(length(result), expected.sum())
                actual = np.searchsorted(result, x, side='right') % 2
                self.assertTrue(np.array_equal(actual, expected), (material, model, result))

    def test_shared_boundaries_multiple_rows(self):
        # Width 6 plus one end-of-line coordinate per row. Touching polygons
        # can produce coincident end and start events within the same row.
        material = np.array([0, 3, 3, 6, 7, 9, 9, 9, 10, 13])
        model = np.array([1, 3, 3, 5, 7, 9, 11, 11, 12, 13])
        result = outside_model(material, model)
        x = np.arange(14)
        expected = np.isin(x, [0, 5, 10, 11])
        np.testing.assert_array_equal(np.searchsorted(result, x, side='right') % 2, expected)


class ContactGroupsTest(unittest.TestCase):
    def test_group_by_archived_type_and_keep_unrouted_contacts(self):
        tips = [dict(point_mm=[x, 0, 0], attr=kind, attr_child=child)
                for x, kind, child in [(0, 1, 0), (.1, 1, 1), (.12, 1, 1), (2, 3, 0)]]
        groups = contact_groups(tips, np.array([[0, 0, 0]]))
        self.assertEqual([(g['attr'], g['attr_child'], g['reference'],
                           g['within_0_01_mm'], g['within_0_1_mm'], g['within_0_5_mm'])
                          for g in groups],
                         [(1, 0, 1, 1, 1, 1), (1, 1, 2, 0, 1, 2), (3, 0, 1, 0, 0, 0)])
        self.assertEqual(groups[1]['median_mm'], .11)
        missing = contact_groups(tips, [])
        self.assertTrue(all(g['median_mm'] is None and not g['within_0_5_mm'] for g in missing))
        self.assertEqual(contact_groups([], []), [])


if __name__ == '__main__':
    unittest.main()
