# Scene localization and car display repair

Goal: Address the user's two failures on images4: localize the earbud case, and keep a verified car position/heading visible even when navigation calibration fails.

Constraints: Existing GS and geometry must use the same coordinate frame. No motor commands, no fabricated target positions, no weakening route checks, no commit/push. Work in the existing checkout; implement and verify inline as authorized.

- [x] Display: add independently validated `car_display_pose` from triangulated marker corners in tools/auto_scene_targets.py; dashboard/dashboard.js reads it before checking table calibration. Tests: verification/auto_targets.py and verification/car_marker.cjs, including invalid marker geometry and failed table calibration.
- [x] Perception: add a focused earphone/earbud-case prompt, conservative alias normalization and mask deduplication; continue excluding masks covering the car code. Keep cables distinct from the target. Test preserved separate instances and rejected generic case labels.
- [x] Reconstruction: verify a lower initial angle improves this dataset; add a bounded fallback only if the default model drops input photos, selecting by registered views then points. Preserve reprojection/cheirality validation and report attempts. Test healthy-model no retry, poor-model recovery and inferior retry rejection.
- [x] Data: rerun current images4 semantics in its original frame first. If using a recovered reconstruction, make a separate job and retrain its GS so points/poses/render stay aligned. Preserve original files and verify case position, car overlay and heading in the browser. Keep navigation disabled if floor evidence is insufficient.
- [x] Regression: run automatic-scene tests, catalogue tests, car-marker Node checks and JS syntax; read actual API result after refreshing the idle preview backend.

Evidence: original images4 registered 3/7, 124 points; independent 8-degree initialization trial registered 5/7, 376 points, mean reprojection error 0.502 px. Short earbud-case prompts detect the silver case; broad headphones prompt confuses cables in the first two registered images.

Outcome: images4 original-frame reprocessing localized earbud_case with 17 points from 001/002/003 and restored independent car_display_pose. Browser verified the GS earbud outline and cyan car heading. Retained original GS/coordinate frame: the 5-view trial had only one readable marker, so replacing the original would lose two-view car localization. Marker-aware selection now protects this case. Navigation remains disabled because only 3 confirmed floor points are available.

Validation: 54 Python regression tests and 8 Node car-display checks passed; JavaScript syntax passed. No hardware movement, scene activation, commit or push.

