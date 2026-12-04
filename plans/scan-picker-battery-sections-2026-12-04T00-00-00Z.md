# Scan picker: battery % and charging sections

**Created:** 2026-12-04
**Status:** Approved (by user, via coordinator) / Executed
**Complexity:** Low
**Technologies:** Vanilla JS, CSS (multirobot_webserver dashboard)

## Task Description
Show battery % and charging state per robot in the DEPLOY modal's NEARBY scan
picker, using the (already implemented) `/api/scan` battery fields and the
`/api/scan/battery` sweep poll, and group the list by battery state.

## Requirements
- Per-robot chip meta: battery % (`NN%`, `NN% chg` while charging, `full` when
  on cradle and charged), `…` while pending/reading, `?` on error/none with the
  error in the chip tooltip.
- Sweep progress `battery done/total…` in the scan notes line while running;
  poll `/api/scan/battery` every 2 s, stop when state != running.
- Sections: CHARGING (charging === true or charger_state === "charged"),
  NEEDS CHARGING (pct < 40), AVAILABLE (pct >= 40), BATTERY UNKNOWN (pct null,
  or never read when the sweep was cancelled). While running, unread robots
  sit in a READING BATTERY section and move as results arrive.
- 40 lives in one constant `BATTERY_AVAILABLE_PCT`.
- Selection, ALL/NONE, saved groups and ADD SELECTED keep working across
  sections; low-battery robots stay selectable.

## Design
```
[ NEARBY ]                         [ALL] [SCAN]
READING BATTERY (2)
 [x] SB-3660   …     [x] SB-1FA8   …
CHARGING (1)
 [x] SB-33E3  full
NEEDS CHARGING (1)
 [x] SB-DADB  22%
AVAILABLE (2)
 [x] SB-3AAC  87%    [x] SB-E531  64%
BATTERY UNKNOWN (1)
 [x] SB-418F   ?
6 found · battery 4/6…
```
Section headers are full-width rows inside the existing `#scanGrid`, so
every checkbox stays under `#scanGrid` and the existing selection code is
unchanged. RSSI moves from the chip meta into the chip tooltip.

## Steps
1. `static/js/app.js`: add `BATTERY_AVAILABLE_PCT`, pure
   `scanBatteryGroup(robot, sweepRunning)`, `SCAN_SECTIONS`.
2. Split `renderScan` into `renderScanGrid` (sectioned, preserves ticks across
   re-renders, skips re-render when nothing changed) and `renderScanNotes`
   (adds sweep progress); add `scheduleScanBatteryPoll` / `stopScanBatteryPoll`
   / `pollScanBattery`; `clearScan` stops polling.
3. `static/css/style.css`: `.scan__section` header row, green/red meta for
   charging / needs charging.

## Risks
- Poll after the modal is closed: stops on its own when the sweep ends;
  reopening calls `clearScan`, which stops it.
- Poll failure or a different sweep id: treated as cancelled, unread robots go
  to BATTERY UNKNOWN.

## Testing
- `colcon build/test --packages-select multirobot_webserver` stays green.
- No JS test harness in the package; classification checked ad hoc with node.
- Manual: scan with the server up; watch `…` turn into values and chips move
  sections; tick/untick during the sweep and confirm ticks survive; deploy
  mid-sweep and confirm unread robots land in BATTERY UNKNOWN.

## Approval Status
- [x] Approved
- [x] Executed
