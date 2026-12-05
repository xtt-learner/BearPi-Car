"""Target-panel regressions: expose detections without inventing positions."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from target_catalogue import complete_target_catalogue


class TargetCatalogueTests(unittest.TestCase):
    def test_missing_3d_detections_are_visible_but_never_navigable(self):
        scene = {"targets": [], "semantics": {"unlocalized": [
            {"label": "book", "name": "书", "view": "1.jpg", "score": .8},
            {"label": "book", "name": "书", "view": "2.jpg", "score": .7},
            {"label": "headphones", "name": "耳机", "view": "1.jpg", "score": .9}]}}
        result = complete_target_catalogue(scene)
        self.assertEqual([x["name"] for x in result], ["书", "耳机"])
        for item in result:
            self.assertEqual(item["status"], "unlocalized")
            self.assertFalse(item["web_ready"])
            self.assertNotIn("geometry", item)
            self.assertIn("unavailable_reason", item)
            self.assertEqual(item["review_state"], "unconfirmed")
            self.assertIn("可能", item["unavailable_reason"])
            self.assertNotIn("已识别到", item["unavailable_reason"])
        self.assertEqual(result[0]["view_count"], 2)
        self.assertIn("book", result[0]["keywords"])
        self.assertEqual(scene["targets"], [])

    def test_already_localized_class_is_not_added_as_fake_second_object(self):
        target = {"id": "laptop", "name": "电脑", "keywords": ["laptop"], "status": "reachable"}
        result = complete_target_catalogue({"targets": [target], "semantics": {"unlocalized": [
            {"label": "laptop", "name": "电脑", "view": "1.jpg"}]}})
        self.assertEqual(result, [target])

    def test_multiple_trusted_instances_are_preserved(self):
        targets = [{"id": "cup_1", "name": "杯子1", "keywords": ["cup"]},
                   {"id": "cup_2", "name": "杯子2", "keywords": ["cup"]}]
        self.assertEqual(complete_target_catalogue({"targets": targets}), targets)

    def test_no_hallucinated_search_target_or_floor_or_robot(self):
        scene = {"semantics": {"unlocalized": [{"label": "tabletop"}, {"label": "robot car"}]}}
        self.assertEqual(complete_target_catalogue(scene), [])

    def test_catalogue_is_idempotent(self):
        scene = {"targets": [], "semantics": {"unlocalized": [{"label": "book", "name": "书", "view": "1"}]}}
        first = complete_target_catalogue(scene)
        scene["targets"] = first
        self.assertEqual(complete_target_catalogue(scene), first)


if __name__ == "__main__":
    unittest.main()
