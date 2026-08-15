# Obstacle Avoidance — design notes (geometry-first)

This package is the LiDAR-only local **watchdog** that dodges hard static obstacles
the planner misses (stumps, logs, stones, trees) and reacts fast to sudden dynamic
entities (people, animals), while leaving traversable vegetation (tall weeds/grass)
alone. It runs at sensor rate, no PCL, no per-frame heap allocation.

## Why the previous approaches were fragile

The old discriminator was **photometric** — Ouster near-IR (ambient) / reflectivity
thresholds to tell vegetation from solid. That works only after re-tuning for each
terrain and lighting condition. A later "adaptive ambient EMA + reflectivity" version
made it worse (almost everything became an obstacle), because:

- the Z-band was an accidental thin slice (config didn't set it, so loader defaults
  `-0.10…0.15 m` won) in which a weed stem and a tree stump are identical;
- the adaptive-ambient baseline collapses in low/uniform light and `min_reflectivity`
  was effectively no filter;
- the detector never used 3-D structure at all.

## Current approach: classify by SHAPE, not brightness

### 1. Relevance = the drivable vertical envelope (height above *local* ground)
A return only matters if it sits between a crossable floor and the robot's top,
measured as height above the **local** ground (forest terrain slopes, so a fixed
sensor-frame band is wrong):

- below `crossable_height` → driven over → ignore;
- above `robot_height` (canopy, overhanging branches) → passed under → ignore;
- in between → eligible.

Local ground is estimated cheaply per direction: track the minimum `z` per
`(sector, range-bin)` over *all* points, then take a windowed lower envelope along
range within each sector (`ground_smooth_bins`), with gap-fill. `height_above_ground
= z − ground(sector, bin)`.

### 2. Hard obstacle vs vegetation = geometry + near-IR
Per `(sector, range-bin)`, a bin is a **hard obstacle** only if ALL hold:

- **A real vertical surface** — `env_max_z − env_min_z ≥ min_vertical_extent`.
- **A local range peak** — its in-envelope count is `≥ min_peak_ratio ×` the mean count
  of the neighbouring range bins (`± local_window`). A genuine surface concentrates its
  returns at one range; diffuse grass/ground/foliage spreads returns across many bins and
  never forms a peak. (This replaced an earlier "opacity / nothing-behind" test, which
  false-positived on open grass that had nothing behind it.)
- **Wide enough to matter** — the **contiguous** angular width of the structure, measured
  on a fine global-azimuth grid (`fine_az_bins`) at this range, is `≥ min_obstacle_width`.
  This is the key separator between a thin, tall, isolated **weed** (a few cm — the robot
  pushes through it) and a trunk / wall / person / rock. Width is in metres ⇒
  range-invariant. Contiguity (not a min/max azimuth span) is essential: several separate
  thin weeds in one sector must not be summed into one "wide" blob.
- **Not vegetation by near-IR** — see below.

Each sector reports the **nearest** bin that passes (scan near→far), so porous grass in
front of a real obstacle is skipped and the obstacle behind is found.

### 2b. Automatic near-IR vegetation veto
Geometry alone cannot separate a *dense, tall* thin-weed field from solid surfaces (dense
weeds collectively look like a wide, range-concentrated, vertical structure). Near-IR does:
vegetation (chlorophyll) is bright in near-IR; ground/bark/stone are darker.

To avoid per-scene / time-of-day threshold tuning, the split is **automatic**: each frame
we run **Otsu's method** over the near-IR histogram of all in-radius points (robust 2–98 %
bounds) to find the dark/bright class boundary, then **EMA-smooth** it across frames
(`nearir_ema_alpha`). A candidate bin whose mean near-IR is in the bright class is **vetoed**
as vegetation. Because the whole histogram scales with sunlight, the threshold self-adjusts —
nothing to hand-tune. Toggle with `use_nearir_veto` (default on). Bag tests show it removes
the bulk of tall-weed flags while only lightly touching real-obstacle scenes.

## Pipeline (per frame, in `ObstacleDetector::process`)
1. **Pass 1** — crop to `max_horiz_dist`, bin into the polar grid, update per-bin
   `ground_min_z` and the viz column-min scan; stash compact point records.
2. **Ground profile** — per-sector windowed lower envelope of `ground_min_z` + gap fill.
3. **Pass 2** — keep returns with `crossable_height ≤ height_above_ground ≤ robot_height`;
   accumulate per-bin `count`, `env_min_z/env_max_z`, `sum_nearir`, and the fine global-
   azimuth occupancy (for width); emit viz points.
4. **Auto near-IR threshold** — Otsu over the frame's near-IR, EMA-smoothed.
5. **Sweep** — per sector, pick the nearest bin passing vertical-extent + range-peak +
   contiguous-width + near-IR-veto. Tag that bin's points as obstacles (coloured in the
   viz cloud; all other in-envelope points are flat grey).

Downstream the `NOMINAL/AVOIDING/COASTING` state machine, goal transform, and
`VisualizationManager` are unchanged.

### Potential field: goal pull is clearance-gated
The attractive (goal) term is `k_att · frontal_clearance² · goal_dir`. The `frontal_clearance²`
gate is essential: with a constant goal pull (the original `k_att=5`), the goal term swamped
repulsion and steered the robot **straight into** frontal obstacles (bag-measured: push pointed
toward the nearest obstacle 53 % of frames, mean |push−goal| 21°). Gating the goal by frontal
clearance (and lowering `k_att` to 2.0) makes the goal fade to zero as a frontal obstacle
reaches `d_stop`, so avoidance takes over when it matters (after: toward-obstacle 16 %, mean
|push−obstacle| 131°) while the goal still guides when the front is clear.

## Tuning
Knobs are **structural**, not photometric. The two that matter most are the robot-geometry
heights — set them to the real platform:
- `crossable_height` — the vertical clearance the robot drives through/over (in a weed
  field this is high, e.g. **0.60 m**; it is the single biggest false-positive control);
- `robot_height` — the real top of the robot.

Then `min_vertical_extent`, `min_obstacle_width`, `min_peak_ratio`, `min_density_hits`.
The near-IR veto (`use_nearir_veto`) has **no threshold to tune** — it is automatic (Otsu)
and self-adjusts to light. See `config/ouster_obstacle_avoidance.yaml`.

## Verification
Replay a forest bag and inspect `/lidar_avoidance_node/{obstacle_cloud,markers,state_marker}`
in RViz:
- grass/weeds not occupied; trunks/stumps/people occupied at correct range/bearing;
- logs/stones above `crossable_height` occupied, ground clear;
- overhead branches above `robot_height` not occupied;
- on a slope, ground stays clear (local-ground estimate tracks terrain);
- a person walking across the front trips `AVOIDING` within ~1 frame and clears after.
Check the callback stays well under the frame period (runs at full sensor rate, ~10–20 Hz).

### Tested on bags (headless, `/tmp` scripts)
- `dataset_2026-05-20-…` (dense tall thin-weed field): mean occupied sectors 31.6 → **14.9**,
  AVOIDING pulses 927 → **15** after `crossable_height=0.6` + auto near-IR veto; the
  constant-range weed-mat arcs disappear and flags become localized clusters.
- `rtk_2026-03-17-…` (paths/lot/trees): real structures still flagged; the veto removes
  only ~1.4 sectors of that scene, i.e. it is vegetation-specific, not a blanket cut.

### Known limits / future signal
- Neither test bag brings an obstacle within `d_warn` (1 m), so close-range dodge/stop and
  sudden-dynamic reaction still need a live or closer-range test.
- A wall/log oriented **radially** (edge-on) presents little angular width and may be
  under-flagged — acceptable since it is parallel to travel, but worth noting.
- **Head-on local minimum (potential field):** for a single obstacle dead-ahead with the
  goal directly behind it, repulsion and goal are collinear, so the robot turns away/stops
  rather than picking a side to go around — naive potential fields don't inject a tangential
  "go around" term. If that shows up in practice, the cleaner fix is to steer toward the
  most-open sector (biased by goal) instead of summing radial vectors.
- If Ouster **dual returns** are available, first-vs-last-return disagreement is another
  automatic vegetation cue that could complement the near-IR veto.
