# Retune HeadingEKF process noise for covariance consistency

**Created:** 2026-11-04T00:00:00
**Status:** Pending Approval (analysis done; change validated on a scratch copy, not applied to the repo)

## Task Description
`HeadingEKF` (`src/overhead_tracking/overhead_tracking/ekf.py`) used q_pos=1000 and q_th=0.1. Those values were grid-tuned to minimise the 0.5 s blind error, which leaves the covariance about 4x too pessimistic. As a result the `TrackManager` gate hits its 50 cm cap after about 0.25 s of coasting. The goal is a Q whose covariance matches the real errors from 1 frame to 1 s of blind prediction, without making tracking worse.

## Analysis
- **Data:** `kf_20261005_171405`
  - SB-418F has LED heading and commands.
  - SB-3660 has commands; its 20 "LED" fixes are spurious, so it was run with no heading.
  - 8 robots are stationary.
- **Data:** `motion_20261005_164754` and `motion_20261005_165734`
  - 12 robots each, no commands and no LEDs.
  - 3 robots move in each run, at speeds up to 255 (about 155 cm/s).
- **Method:**
  - Starting every 3rd frame, copy the (EKF, CommandHistory) pair and predict only, with no measurements.
  - At each horizon in {1 frame, 0.1, 0.2, 0.3, 0.5, 0.75, 1.0 s}, compare the prediction to the measured blob.
  - NEES uses S = P + R.
  - Phases come from the commands in effect over [t0 - 1.5 s, t0 + h].
- **Findings:**
  - **Position:** the errors are roughly linear in h, from the start/stop lag. q_pos=1000 gives NEES/2 between 0.00 and 0.09, so it is far too pessimistic.
  - **Robots with heading:** q_pos=100 gives a chi² 95% fraction of 0.96 to 0.97, and 97.6 to 99.4% of errors fall inside the 3σ gate, over 0.3 to 1 s. Mean NEES/2 is about 0.5 because the tails are heavy; q_pos=50 gives a mean of 1.0 but only 0.91 coverage.
  - **Robots without heading:** the speed is not applied, so the random walk has to carry the whole motion. These tracks need q of about 500. A single q_pos=100 for every robot made coasting no-heading tracks go LOST, then UNRESOLVED, in a replay stress test.
  - **Theta:** q_th=0.1 is overconfident (tracking NIS 2.09). q_th=0.3 gives NIS 1.03 and a chi² fraction of 0.94.
  - **R:** stationary jitter is about 0.0002 cm² against r_pos=0.05. Moving centroids have about 0.3 cm of innovation, so r_pos stays where it is as a floor. Stationary LED jitter of 1.3 to 1.5 degrees matches r_th=0.001, which also stays.

## Detailed Plan
### Step 1: ekf.py
- Change the defaults to q_pos=100 and q_th=0.3.
- Add a new keyword `q_pos_no_heading=500.0`, which `predict()` uses while `theta_known` is False.
- Add a comment at the defaults recording the data, the method and the date.
- Patch: `/tmp/claude-1000/-home-svaghela-sphero-ros2/62646a7e-6043-4033-822f-1b037a45c2c4/scratchpad/ekf_q_retune.diff`

### Step 2: tests
- `test_ekf.py`: add `test_position_noise_is_larger_without_heading`.
- `test_track_manager.py`: `test_gate_grows_with_covariance_between_bounds` now checks:
  - the gate at 0.4 s is 3σ = 19 cm with heading and 42 cm without;
  - the 50 cm cap is reached at 3 s.
- `track_manager.py` defaults are unchanged.

### Step 3: verify
`PYTHONPATH=src/overhead_tracking python3 -m pytest src/overhead_tracking/test/test_ekf.py src/overhead_tracking/test/test_track_manager.py src/overhead_tracking/test/test_blobs.py`

## Expected Outcomes
- With heading:
  - the gate stays at 15 cm (its minimum) for coasts up to about 0.25 s;
  - it is about 23 cm at 0.5 s and about 43 cm at 1 s;
  - it reaches the 50 cm cap at about 2.8 s when stationary.
- Without heading, the gate is about 21 cm at 0.1 s and 47 cm at 0.5 s.
- The 0.5 s blind error goes from 4.37 to 4.39 cm (p90 from 8.16 to 8.27).
- The tracking innovation goes from 0.300 to 0.307 cm.

## Potential Risks & Considerations
- Essentially one robot with heading (SB-418F, about 30 s) and speeds of 60 to 120. The result is robust in the sense that q_pos from 70 to 150 all gives a chi² fraction of at least 0.94, but this is not multi-robot evidence.
- A wrong LED heading, for example a neighbour's LEDs, is no longer masked by a huge Q.
- Found during this work, not fixed:
  - `TrackManager._theta()` returns None while `theta_known` is False.
  - So a track added without theta never gets its first LED fix.
  - This makes every track in `replay_tm.py` heading-less.

## Testing Plan
- pytest, as in step 3.
- Real-data checks, run from the scratchpad:
  - `consist.py`, `sweep.py`: consistency;
  - `tmstress.py`: replay with blobs hidden for 0.5, 1.0 and 1.5 s.

## Approval Status
- [x] Waiting for user approval
- [ ] Approved
- [ ] Executed
