"""Present every recognized category while keeping uncertain detections view-only."""
from collections import defaultdict
import re


def complete_target_catalogue(scene):
    targets = list(scene.get("targets", []))
    localized_labels = {str(word).strip().lower() for target in targets
                        for word in [target.get("label", ""), *target.get("keywords", [])]}
    grouped = defaultdict(list)
    for record in scene.get("semantics", {}).get("unlocalized", []):
        label = str(record.get("label", "")).strip().lower()
        if not label or label.startswith("##") or label in ("tabletop", "table", "robot car"):
            continue
        if label not in localized_labels:
            grouped[label].append(record)
    identifiers = {target["id"] for target in targets}
    for label, records in sorted(grouped.items()):
        slug = re.sub(r"[^a-z0-9]+", "_", label).strip("_")
        if not slug:
            continue
        identifier = "detected_" + slug
        while identifier in identifiers:
            identifier += "_unlocalized"
        identifiers.add(identifier)
        names = [record.get("name") for record in records if record.get("name")]
        name = names[0] if names else label
        views = sorted({record["view"] for record in records if isinstance(record.get("view"), str)})
        targets.append({
            "id": identifier, "label": label, "name": name, "keywords": [label, name, identifier],
            "status": "unlocalized", "review_state": "unconfirmed", "reachability": "unlocalized", "web_ready": False, "live_ready": False,
            "views": views, "view_count": len(views), "detection_count": len(records),
            "unavailable_reason": f"模型给出{name}检测候选，尚未通过多视角三维定位，可能包含误检，不能作为导航目标。请结合原图和掩码核对。",
        })
    return targets
