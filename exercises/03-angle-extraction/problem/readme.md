# 03 — Angle Extraction: Problem

## Task

1. Load the first 5 frames from `test_data/frames/` using `frame_loader.py`.

2. For frame 0, manually compute the expected (q1, q2) using the known
   trajectory start: `q1 = π/2 = 90°`, `q2 = π/6 = 30°`.

3. Run `angle_extractor.extract_angles([frame_0])` and compare to your
   hand-computed values. Are they within 2 degrees?

4. Plot the extracted q1(t) and q2(t) overlaid on the expected trajectory
   from `test_data/golden/golden_trajectory.csv`.

5. **Incomplete feature**: The current `angle_extractor.py` does not
   handle the case where a marker is out-of-frame (e.g., the arm swings
   past the image boundary). Add a `fallback_to_previous` parameter that
   reuses the previous frame's angles when a marker is not found.
