# Overhead tracking: raw-byte capture, colour worker, frame-driven processing, finish-up

**Created:** 2026-11-04T20:15:00
**Status:** Executed (steps 3, 6 wiring, 10 and decisions 1 + 3 of the user-approved
`overhead-tracking-blob-ekf-port-2026-11-04T00-00-00.md`; user asked to continue coding and
testing while away; no commit, live test tomorrow)

## Task Description
Finish the overhead_tracking port: raw MJPEG capture + gray decode with frame sequence numbers,
LED heading from `ColorWorker` paired by sequence number, processing driven by frames at 60/30 Hz,
optional raw JPEG topic, post-link tracking LEDs + reconnect re-apply, nudge 1.0 s default,
dead code + doc cleanup.

## Detailed Plan
1. `camera.py`: `Frame(seq, stamp, gray, jpeg)`; V4L2 `CAP_PROP_CONVERT_RGB=0`, bytes copied once,
   `imdecode(IMREAD_GRAYSCALE)` on the grab thread; Replay same decode, seq = pass*n + index;
   all sources: `latest_frame()` (old latest_gray semantics, lockstep promotes),
   `current_frame()` (never advances), `wait_frame(after_seq, timeout)`; `latest_gray()` kept as a
   wrapper; `latest_bgr()` removed. Sim: jpeg None (no colour), paced `wait_frame`.
2. Node: `led_color_space` -> `ColorWorker(mode)`; per processed frame submit(seq, jpeg) before blob
   detect, get(seq) after; LED only for unsplit blobs; skip when not ready; close on shutdown.
   Services needing colour (arena detect, aim) decode the frame's own jpeg. Annotation stays gray.
3. Node: processing thread (`start_processing()` from `main`, so tests stay single-threaded)
   replaces `_tick`/`_pump_source` timers; `track_rate_hz` 60|30 (else warn -> 60), 30 = every 2nd
   frame by seq; lockstep pulled only while active (as before); `publish_rate_hz` default 0.0;
   `~/state` diag gains processed fps + process ms.
4. `publish_raw_jpeg` (false) -> `~/camera/compressed` raw bytes, frame stamp.
5. `nudge_duration_sec` 1.0; tracking LEDs after linking (main black, front green, back red) and
   re-applied on reconnect; delete `heading_from_spine` + tests + docstring; doc + stale comments.
6. Tests (new: pairing, decimation, raw jpeg, LEDs, rate validation), build overhead_tracking only,
   replay table on domain 79 (lockstep 60/30, hsv/bgr), realtime timing 2 and 8 robots.

## Risks
- Lockstep: idle loop must not eat frames before linking (kept: only pulls while active).
- Thread safety: processing thread vs executor; tracks under `_tracks_lock`; publishers created
  only from service threads (unchanged).
- Never /dev/video0, never domain 0, no commit; other packages untouched.

## Approval Status
- [x] Parent plan approved by user; continuation relayed by coordinator
- [x] Executed 2026-11-04 (not committed; live test first)
