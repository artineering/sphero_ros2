# ColorWorker output colour space: hsv | bgr

**Created:** 2026-11-04T16:00:00
**Status:** Executed

## Task Description
Make `ColorWorker` output configurable (`mode='hsv'|'bgr'`) for experiments; `led_heading`
takes the colour space explicitly. heading.py stays the single source of LED logic.

## Detailed Plan
1. color_decode.py: `ColorWorker(mode='hsv')`, ValueError on other values, `mode` attr +
   `is_hsv` property; worker converts to HSV only in hsv mode.
2. `led_heading(color, u, v, *, is_hsv, ...)`: required keyword-only (no default), callers pass
   `worker.is_hsv`; forwarded to `heading.find_led(is_hsv=...)`.
3. test_color_decode.py: parametrise worker/led_heading tests over both modes; identical
   headings across modes; get() colour space per mode; bad mode raises.
4. Equivalence over recordings/kf_20261005_171405 + worker timing per mode.
5. One line in plans/led-heading-hsv-once-2026-11-04T15-25-00.md: node param `led_color_space`.

## Expected Outcomes
- Both modes bit-identical headings; tests pass.

## Potential Risks & Considerations
- Only edits color_decode.py, its test and the plan; node/yaml/launch owned by another agent.

## Testing Plan
`PYTHONPATH=src/overhead_tracking python3 -m pytest src/overhead_tracking/test/test_color_decode.py src/overhead_tracking/test/test_heading.py`

## Approval Status
- [x] Delegated by coordinator
- [x] Executed
