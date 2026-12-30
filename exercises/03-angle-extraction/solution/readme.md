# 03 — Angle Extraction: Solution

## Verification Script

```python
import math, sys
sys.path.insert(0, '.')
from robotdyn.frame_loader import load_frames
from robotdyn.angle_extractor import extract_angles

frames = load_frames('test_data/frames')
q1, q2 = extract_angles(frames[:5])

print(f'q1[0] = {math.degrees(q1[0]):.1f}°  (expected 90.0°)')
print(f'q2[0] = {math.degrees(q2[0]):.1f}°  (expected 30.0°)')
```

## Fallback Implementation

```python
def extract_angles(frames, fallback_to_previous=False):
    q1_raw, q2_raw = [], []
    prev_q1, prev_q2 = None, None
    for frame in frames:
        try:
            base  = _find_marker_centroid(frame, ...)
            elbow = _find_marker_centroid(frame, ...)
            tip   = _find_marker_centroid(frame, ...)
            q1_i = math.atan2(-(elbow[1]-base[1]),  elbow[0]-base[0])
            q2_i = math.atan2(-(tip[1]-elbow[1]),   tip[0]-elbow[0]) - q1_i
            prev_q1, prev_q2 = q1_i, q2_i
        except ValueError:
            if fallback_to_previous and prev_q1 is not None:
                q1_i, q2_i = prev_q1, prev_q2
            else:
                raise
        q1_raw.append(q1_i)
        q2_raw.append(q2_i)
    return np.unwrap(q1_raw), np.unwrap(q2_raw)
```
