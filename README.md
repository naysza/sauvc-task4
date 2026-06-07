# sauvc_task4_sim — SAUVC Task 4 Communication & Localization BT Package

Complete, terminal-testable ROS 2 Humble package for the SAUVC 2026
**Communication & Localization** task (coloured-flare localisation + ordered bump sequence).

## Task Summary

After the Navigation task succeeds, the team is told the order in which to bump
**three coloured flares** (Red, Yellow, Blue). The AUV must:

1. Receive the order string over a comms channel (e.g. `"R-B-Y"`)
2. Localise and bump each flare, causing its golf ball to drop
3. Score bonus points by hitting all three in the specified order

| Achievement                              | Points |
|------------------------------------------|--------|
| Ball drops from any flare (×3 possible)  | 20 each |
| All 3 bumped **in specified order**       | +60 bonus |
| **Max total**                             | **120** |

## Architecture

```
┌──────────────────────────────────────────────────────────────────┐
│  mock_arena_node.py        (Python, interactive terminal)        │
│  Publishes: /mock/depth, /mock/flare_visible, /mock/flare_color  │
│             /mock/flare_yaw_error, /mock/flare_dist,             │
│             /mock/ball_dropped                                   │
│  Publishes: /comms/flare_order   (e.g. "R-B-Y")                 │
└───────────────────────┬──────────────────────────────────────────┘
                        │ ROS 2 topics
┌───────────────────────▼──────────────────────────────────────────┐
│  bt_executor_main.cpp          (C++ ROS 2 node)                 │
│  • Subscribes to /mock/* and /comms/flare_order                 │
│  • Copies data → shared BT Blackboard                           │
│  • Tracks per-bump order compliance → sets IN_ORDER flag        │
│  • Ticks BT at 10 Hz                                            │
│  • Publishes /mission/cmd_vel, /mission/status                  │
└───────────────────────┬──────────────────────────────────────────┘
                        │ Blackboard (shared memory, no ROS)
┌───────────────────────▼──────────────────────────────────────────┐
│  SAUVC_Task4.xml      (BehaviorTree.CPP v4)                     │
│  ┌────────────────────────────────────────────────────────────┐  │
│  │ Sequence (root)                                            │  │
│  │  ├─ DiveToDepth                                           │  │
│  │  ├─ SubTree: BumpOneFlare  (flare 1)                      │  │
│  │  │    ├─ SetNextTarget                                     │  │
│  │  │    ├─ Fallback: FindTargetFlare                        │  │
│  │  │    │    ├─ IsTargetFlareVisible                        │  │
│  │  │    │    └─ SearchForFlare  (rotate until found)        │  │
│  │  │    ├─ AlignWithFlare                                    │  │
│  │  │    └─ ApproachAndBump                                   │  │
│  │  ├─ SubTree: BumpOneFlare  (flare 2)                      │  │
│  │  ├─ SubTree: BumpOneFlare  (flare 3)                      │  │
│  │  └─ CheckOrderCompliance                                   │  │
│  └────────────────────────────────────────────────────────────┘  │
│                                                                  │
│  C++ plugins: bt_nodes.hpp / .cpp  (ZERO ROS 2 code)           │
└──────────────────────────────────────────────────────────────────┘
```

## Build

```bash
# 1. Place package in workspace
cd ~/ros2_ws/src
cp -r /path/to/sauvc_task4_sim .

# 2. Install dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# 3. Build
colcon build --packages-select sauvc_task4_sim --symlink-install

# 4. Source
source install/setup.bash
```

## Terminal Test (3 terminals)

### Terminal 1 — Mock Arena (interactive)

```bash
source ~/ros2_ws/install/setup.bash
ros2 run sauvc_task4_sim mock_arena_node.py
```

### Terminal 2 — BT Executor

```bash
source ~/ros2_ws/install/setup.bash
BT_XML=$(ros2 pkg prefix sauvc_task4_sim)/share/sauvc_task4_sim/bt_trees/SAUVC_Task4.xml
ros2 run sauvc_task4_sim bt_executor_main \
    --ros-args \
    -p bt_xml_path:=$BT_XML \
    -p tick_rate_hz:=10.0
```

### Terminal 3 — Monitor (optional)

```bash
source ~/ros2_ws/install/setup.bash
ros2 topic echo /mission/cmd_vel
# or
ros2 topic echo /mission/status
```

## Test Scenarios

### Scenario A — Full happy path (ordered)

Run auto demo: in mock_arena terminal, type `a` + ENTER.

Expected sequence:

1. Order `R-B-Y` published on `/comms/flare_order`
2. BT dives to 1.0 m → `DiveToDepth` returns SUCCESS
3. `SetNextTarget` → `current_target = "R"`
4. Red flare appears → `IsTargetFlareVisible` returns SUCCESS
5. `AlignWithFlare` nulls the yaw error
6. `ApproachAndBump` surges in, ball drops, reverses out → `bumped_count = 1`
7. Repeat for Blue, then Yellow
8. `/mission/status` → `"SUCCESS_ORDERED"` (120 pts possible)

### Scenario B — Unordered bumps (20 pts per flare only)

1. Start executor. Type `d` ×6 in mock terminal to dive.
2. Do NOT send an order string.
3. Type `r`, reduce yaw with `1`, reduce dist with `3` ×5.
4. Type `5` (ball dropped).
5. Repeat for `y`, then `b`.
6. `/mission/status` → `"SUCCESS_UNORDERED"` (60 pts)

### Scenario C — Flare lost mid-approach

1. While the BT is in `ApproachAndBump`, press `4` to hide the flare.
2. `SearchForFlare` re-triggers; AUV rotates to relocate.
3. Press correct colour key again to restore the flare.

### Scenario D — Wrong order

1. Send order `R-B-Y` but bump Yellow first.
2. Executor logs `[ORDER] Out-of-order bump`.
3. `IN_ORDER = false`; status → `SUCCESS_UNORDERED`.

## Blackboard Key Reference

| Key              | Type   | Direction | Description                        |
|------------------|--------|-----------|------------------------------------|
| depth            | double | → BB      | metres, positive downward          |
| flare_visible    | bool   | → BB      | any flare detected in frame        |
| flare_color      | string | → BB      | "R" \| "Y" \| "B" \| ""            |
| flare_yaw_error  | double | → BB      | px from centre, +right             |
| flare_dist       | double | → BB      | px (proxy for range)               |
| ball_dropped     | bool   | → BB      | flare contact / ball knocked out   |
| order            | string | → BB      | e.g. "R-B-Y"                       |
| cmd_heave        | double | BB →      | -1..+1, +1 = downward              |
| cmd_surge        | double | BB →      | -1..+1, +1 = forward               |
| cmd_sway         | double | BB →      | -1..+1, +1 = right                 |
| cmd_yaw          | double | BB →      | -1..+1, +1 = clockwise             |
| bumped_count     | int    | internal  | how many flares bumped so far      |
| current_target   | string | internal  | "R" \| "Y" \| "B"                  |
| in_order         | bool   | internal  | all bumps matched the order        |
| mission_status   | string | BB →      | RUNNING / SUCCESS_ORDERED / etc.   |

## Pool Tuning Checklist

- [ ] `target_depth` — measure camera elevation vs flare tips in the pool
- [ ] `align_tol_px` — tune once camera FOV vs flare diameter is known
- [ ] `yaw_kp` — reduce if heading oscillates during alignment
- [ ] `bump_dist_px` — set to pixel size of flare when AUV is ~10 cm away
- [ ] `surge_speed` — keep ≤0.4 to avoid knocking the flare over vs bumping cleanly
- [ ] `reverse_sec` — long enough to fully clear the flare before searching for the next
- [ ] `search_yaw_rate` — slow enough not to overshoot the narrow flare (1.6 cm diameter!)
# sauvc-task4
