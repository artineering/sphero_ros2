# LED heading: HSV once per frame on the colour worker

**Created:** 2026-11-04T15:25:00
**Status:** Executing (delegated by coordinator; edits gated by the permission system)

## Task Description
Convert the half-res colour frame to HSV once per frame on `ColorWorker`'s thread
instead of twice per robot inside `heading.find_led`; keep `heading.py` the single
source of the hue thresholds / LED logic; prove headings unchanged on
kf_20261005_171405 (2471 frames); measure before/after.

## Analysis (micro-benchmark, Pi 5, 1200 real find_led calls)
- current find_led: ~106 us/call = cvt patch ~10 + numpy hue/sat/val mask ~26 +
  connectedComponents ~24 + Python overhead.
- HSV once alone saves only ~8 us/call (97 us). The numpy mask and the CC call dominate.
- HSV once + cv2.inRange mask: 53 us; + skip CC when the mask is empty: 29 us.
  All variants bit-identical to current on the sample.
- Precomputed full-frame masks: 17 us/call but 3.4 ms extra on the worker -> rejected.
- Full half-res HSV conversion on the worker: ~1.0-1.3 ms.

## Detailed Plan
1. heading.py: `find_led(img, ..., is_hsv=False)`; mask via one `cv2.inRange`
   helper derived from the hue ranges (degrees -> OpenCV 0..179, exact for integer
   hue); early return when the mask is empty. Old positional signature unchanged.
2. color_decode.py: worker converts to HSV right after the decode and returns the
   HSV image; `led_heading` passes `is_hsv=True`.
3. Tests: exhaustive inRange-vs-old-numpy mask equivalence; is_hsv path equals BGR
   path; worker returns HSV.
4. Equivalence over all 2471 frames, old vs new led_heading (and old vs new
   full-res find_led as the node/scripts use it).
5. Timing: worker per frame, per-robot lookup, total @60 Hz with 10 blobs,
   synthetic 16 lit robots. Report uptime/load.

## Expected Outcomes
- Bit-identical headings; per-robot lookup ~3x cheaper; worker +~1 ms.

## Potential Risks & Considerations
- Node (`_camera_heading`) calls find_led directly with full-res BGR: keeps working,
  not edited (owned by another agent). It gets the inRange/early-out speedup too.
- `ColorWorker.get` now returns HSV, not BGR (no non-test caller yet).

## Testing Plan
`PYTHONPATH=src/overhead_tracking python3 -m pytest src/overhead_tracking/test/test_color_decode.py src/overhead_tracking/test/test_heading.py`

Node wiring (later step): param `led_color_space` (`hsv` | `bgr`, default `hsv`) -> `ColorWorker(mode=...)`; call `led_heading(..., is_hsv=worker.is_hsv)`.

## Approval Status
- [x] Delegated by coordinator
- [x] Executed (see report; worker-cost caveat)
