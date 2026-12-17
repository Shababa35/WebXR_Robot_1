# XR-Assisted Winter Recovery System

Browser-based WebXR + three.js simulation of winter-aware delivery robot navigation, stuck recovery, and operator takeover (headset or desktop).

Course mini project continuing *Exercise 5 – Path Planning*: the Exercise 5 straight-line planner is kept as a baseline, and replaced by an A* planner that goes around obstacles and finds the optimal path on the grid.

## Quick start

```bash
npm install
npm run dev
```

Open the local URL (default `http://localhost:5173`). For WebXR on a headset, use a device that supports immersive-vr and open the page over HTTPS or localhost. On a desktop, the Immersive Web Emulator browser extension works too (use **controller** mode, not hand mode).

## Path planning (`src/navigation/planner.ts`)

| Route mode | Algorithm | Obstacles | Snow / ice |
| --- | --- | --- | --- |
| Straight line (Ex. 5) | `interpolateCoordinates`, 0.1 m steps | Ignored — drives into them | Ignored |
| Shortest A* | A*, uniform cost | Impassable | Ignored |
| Winter A* (default) | A*, terrain-weighted cost | Impassable | Clear 1, ice 4, deep snow 12 |

- **Map** (`grid.ts`): 50 × 50 grid of 1 m cells — the equivalent of Nav2's global costmap. Obstacle cells have infinite cost.
- **Neighbours**: 8-connected, straight step 1, diagonal √2. Diagonal moves can't squeeze between or clip blocked cells.
- **Inflation layer**: cells touching an obstacle cost +3, so paths keep a safety margin from walls (like Nav2's inflation layer), and the 1.2 m wide robot doesn't clip corners.
- **Heuristic**: octile distance, which never overestimates (lowest terrain cost is 1), so A* returns the optimal path.
- **Open list**: binary min-heap. A full 50 × 50 plan takes a few milliseconds.
- **Logging**: every plan is logged with `console.debug` (length, cost, risky cells, nodes expanded, time). In Chrome DevTools, set the console level to *Verbose* to see it.
- **Replanning**: when the lidar finds an obstacle on the remaining path, when the wheels discover snow/ice (unknown map), after handover and after the obstacle demos.

Nav2 equivalents: robot's map (`beliefMap.ts`) ≈ global costmap, `planPath` ≈ planner server, `followPath` in `main.ts` ≈ controller, recovery state machine ≈ behavior tree recovery. Planning always starts from the lidar-estimated pose on the robot's own map.

## Lidar, mapping and localization (`src/sensing/`)

The planner and path follower never use the true robot position or the true world. They only use what the robot can sense, the way Nav2 works on the Andino robot:

| File | What it does | Nav2 / ROS 2 equivalent |
| --- | --- | --- |
| `lidar.ts` | 360° 2D lidar: 120 beams, 20 m range, 10 Hz, ±2 cm noise, false returns from falling snow (2 % per beam). Exact grid ray tracing. Sees obstacles only, not snow or ice on the ground. | `/scan` from the lidar driver |
| `beliefMap.ts` | The robot's own occupancy grid with log-odds updates (hits raise a cell, beams passing through lower it, so single snowflake returns don't create obstacles). | Global costmap with static + obstacle layers |
| `localization.ts` | Wheel odometry + gyro, corrected every scan by **correlative scan matching**: candidate poses around the odometry guess are scored by how well the scan lines up with wall surfaces in the map. | AMCL (known map) / slam_toolbox (unknown map) |

**Two map modes** (button **Map: Known / Unknown**):

- **Known**: the robot starts with the static map (walls, snow, ice). The lidar adds anything new, e.g. the brick in demo 4, and the robot replans when a new obstacle lands on its path.
- **Unknown (SLAM)**: the robot starts with an empty map. Walls appear as the lidar sees them, and the robot replans around them. Snow and ice can't be seen by a 2D lidar, so the robot learns them from **wheel slip** and marks them on the map. While its position is uncertain, it stops adding scans to the map, so a lost robot doesn't corrupt its own map.

Path following also has **traction control**: when the wheels slip, the throttle backs off to the gentle band (45 %) until they grip again. (The scripted stuck-recovery does not, which is why it digs in.)

Safety nets so the robot never freezes on its own:
- If it touches a wall, it **slides along it** instead of stopping dead.
- A **bumper**: pushing against something for 0.6 s marks it on the map and triggers a replan (catches anything the lidar missed).
- If a mapping error puts an obstacle under the robot, that cell is cleared (only when the robot is clearly inside the cell, so real walls are never erased), and the planner always starts from the robot's own cell.
- If no path exists on the current map, it waits and retries instead of declaring the goal reached.

**On screen:** red lidar beams and return points, a cyan ring for where the robot *thinks* it is, and a minimap of the robot's own map in the Evaluation panel (and on a floating panel in VR). The minimap also shows the true position (white) and odometry-only position (orange ✕).

**Headless test results** (same code, no browser; START → GOAL, slipperiness 0.7, 12 runs each):

| Test | Result |
| --- | --- |
| Known map, Winter A* | 12/12 reached the goal in 31 s, mean position error 0.02–0.03 m, no wall contact |
| Known map, Shortest A* | 12/12 in 59 s (it crosses snow), mean error 0.02–0.03 m, no wall contact |
| Unknown map, Winter A* | 12/12 in 50–100 s, mean error 0.02–0.05 m; brushes a newly found wall for ~1.7 s in most runs, slides along it |
| Unknown map, Shortest A* | 12/12 in 46–89 s, mean error 0.02–0.04 m; stuck detector fired in 1 of 12 runs |
| Odometry alone (for comparison) | drifts 5–15 m over a mission |
| Wheels spinning in deep snow for 5 s | estimate error 0.01 m; odometry alone 11 m |
| Brick placed in the robot's lane | mapped after the first scan (0.1 s); new path avoids it |

Limitations: collisions are checked at the robot's centre point only, a single long wall with nothing else in range can't fix the position along the wall (the "corridor problem"), and the 20 m range is longer than the Andino's 12 m RPLidar A1 (with 12 m, 3 of 10 unknown-map runs lost their position).

## Why a remote operator can free a stuck robot (`src/navigation/traction.ts`)

The operator gets **no extra power**: same wheels, same speed limits, same terrain. The rescue works because of two winter-driving effects the simulation models:

- **Wheel spin digs in.** In deep snow, throttle above 70 % of the allowed speed builds up *sinkage*, which makes the wheels slip even more. Gentle throttle (≤ 50 %) lets the tyres grip and climb back out. How strongly this happens depends on the snow slipperiness slider (firm snow ≤ 0.2 doesn't dig in).
- **Packed tracks.** Snow the wheels have already rolled over is compacted and grips much better, so reversing along the robot's own tracks is the easiest way out.

The autonomous recovery (rock → hard reverse → rotate) uses fixed, aggressive commands, so in soft snow it digs itself in and asks for help. The XR operator closes the loop:

- sees the packed **tracks** (darker patches) and a **cyan escape line** (a short Dijkstra search to the nearest safe ground; packed cells are cheaper, so it follows the tracks),
- reads **grip / throttle / dug-in %** on the floating sign in VR (or in the status panel on desktop),
- **feels wheel spin** as controller vibration,
- **feathers the analog thumbstick** (or holds Shift on a keyboard) to keep the throttle gentle.

Simulated results after **Force Into Snow** (headless test, time until the robot reaches safe ground):

| Slipperiness | Robot alone | Operator: half-stick reverse on tracks | Operator: full-stick forward |
| --- | --- | --- | --- |
| 0.9 | help after 4.8 s | 14.4 s | still stuck after 90 s |
| 0.7 | help after 4.8 s | 13.7 s | still stuck after 90 s |
| 0.45 | frees itself | 12.7 s | 31.9 s |
| 0.2 | frees itself | 11.8 s | 11.0 s |

## Demo loop

1. **Start Mission** — winter A* path (green) goes around the snow-bank walls and avoids deep snow/ice.
2. Click the **Route** button to cycle Winter A* → Shortest A* (orange) → Straight line (red), then Start Mission again. The straight line runs into a wall; the Evaluation panel shows how many obstacle cells it crosses.
3. **Force Into Snow** — the robot has driven into a drift and dug in. Its recovery (rock → reverse → rotate) spins the wheels, digs deeper and raises the help beacon.
4. **Takeover** (Space, XR trigger, or just push the thumbstick in XR). Half-push the thumbstick backwards (or hold Shift + S) to reverse gently along the tracks, following the cyan line. Full throttle digs the wheels in.
5. Reach clear ground, then **Confirm Handover** (Enter or XR grip). Blocked while stuck / in deep snow.
6. Obstacle buttons **1–4** show scripted recoveries; **4: Brick** ends in a takeover request.
7. Adjust **Snow slipperiness** to change recovery success rate.
8. Click **Map: Known** to switch to **Unknown (SLAM)**, then Start Mission: watch the minimap fill in as the robot explores, and the robot replan around each wall it discovers. **Lidar rays** toggles the beams.

### Controls

| Input | Action |
| --- | --- |
| WASD / arrows | Drive (manual) |
| Shift (hold) | Gentle 40 % throttle |
| Q / E | Turn (manual) |
| Space | Takeover |
| Enter | Confirm handover |
| Enter VR | Immersive WebXR session |
| XR thumbstick | Drive (takes over automatically) |
| XR trigger | Takeover |
| XR grip | Handover |
| XR A / X | Start mission (from idle) |

## Evaluation metrics (HUD)

- Winter vs shortest vs straight-line path length, risky-cell and obstacle-cell crossings
- A* nodes expanded
- Map mode, number of replans, maximum lidar localization error (live errors are on the minimap)
- Recovery success rate under current slipperiness
- Takeover response time (target &lt; 10 s from request to first manual command)
- Handover blocked vs allowed counts

## Scope

Simulation prototype only: simplified kinematics and slip, no real robot hardware or live cameras.

## Hosting on GitHub Pages

The browser can't run `src/main.ts` directly (it's TypeScript, and `three` comes from `node_modules`), so the site has to be **built** first. The included workflow `.github/workflows/deploy.yml` does that on every push:

1. Push the project (without `node_modules`, see `.gitignore`) to GitHub.
2. In the repo: **Settings → Pages → Build and deployment → Source: GitHub Actions**.
3. Push again (or run the workflow from the **Actions** tab). The site appears at `https://<user>.github.io/<repo>/`.

GitHub Pages is HTTPS, so **Enter VR** works on a headset there.

## Scripts

- `npm run dev` — development server
- `npm run build` — typecheck + production build
- `npm run preview` — preview production build
