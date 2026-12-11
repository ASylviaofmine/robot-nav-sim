# robot-nav-sim

**A 2D mobile-robot autonomous navigation simulator — grid path planning and feedback control, implemented from scratch.**

Status: 🟢 **core complete** — planning, control, tracking, real-time replay, GIF export and a single `python main.py` entry point all work and are measured. Remaining: a short technical report and an RRT comparison.

![A* planning and go-to-goal tracking](docs/demo.gif)

*One complete run, recorded with `python main.py --gif`: A\* plans the route (blue), the go-to-goal controller drives the robot along it (red trail, green robot with heading), on a 10×10 grid with a wall that has to be routed around.*

---

## Relation to my graduation project (2027)

> **Status: planned, not yet built.** My graduation project is a **Coco-style
> exploration robot** — a tracked platform with a sensor head, an expressive
> display and a voice interface, so that a person can talk to it and it will
> decide what to look at and how to move. The hardware design is still in
> progress: the platform does not exist yet, and the exact sensing, actuation
> and compute stack is still being chosen. What follows is therefore about
> *method*, not about a finished machine.

This simulator is the software half of the planned project. Concretely, it
already provides the pieces the robot needs on the algorithmic side:

| Requirement | What this repo already gives |
| --- | --- |
| Path planning on a grid with obstacles | A-star over a 10x10 grid, written from scratch |
| Closed-loop motion control + tracking | Go-to-goal feedback controller with measured tracking error |
| Observability of the run | Deterministic replay, parameter sweeps, GIF export |
| Reporting measured, not asserted | The same discipline I will apply to the real robot's odometry error |

The hardware side is what I am designing now; the planning-and-control layer
above it is already validated here. The technical report under `docs/report/`
was written to the same standard I intend for the graduation thesis - measured
results, stated limitations, no numbers that were not actually produced by a run.

---

## What this project is

`robot-nav-sim` is a small simulator for the classic navigation problem: *given a map with obstacles, get a differential-drive robot from a start pose to a goal pose — safely, accurately and observably.*

The robot is not teleoperated and nothing is scripted: the program computes a collision-free route over a grid, then a feedback controller drives the robot along it. The loop is closed — one run plans a route and drives it end to end — and the tracking accuracy it achieves is measured rather than asserted.

```
        map + start + goal
                │
                ▼
      ┌───────────────────┐        planned path         ┌───────────────────┐
      │  planner          │ ─────── (waypoints) ──────► │  controller       │
      │  A* on a grid     │                             │  go-to-goal + PID │
      │  (RRT: planned)   │                             └───────────────────┘
      └───────────────────┘                                       │
                                                                  ▼
        robot pose (x, y, θ)  ◄──────── kinematics ───────  wheel commands
                │
                └──► measured: time, distance, end-point error, cross-track error

      ┌───────────────────┐
      │  Pygame viewer    │  ← replays one run, frame by frame
      └───────────────────┘
```

## Goals

- Implement the full navigation stack — planning, kinematics, control, simulation — **from scratch**, without a robotics framework, so every formula in the loop is code I can explain.
- Turn control-theory coursework (PID, damping, steady-state error, disturbances) into a **running, verifiable** system rather than transfer functions on paper.
- Keep the project honest: every claim in this README is backed by a script in `tools/` that anyone can re-run.

## Repository layout

| Path | Contents |
|---|---|
| `src/grid.py` | The `Grid` map (free/wall cells, out-of-bounds treated as wall) and cell↔world coordinate conversion. Depends on nothing. |
| `src/planner.py` | A\* search with a Manhattan heuristic; returns `None` when the goal is unreachable. Depends only on `grid`. |
| `src/controller.py` | Waypoint-tracking controller (go-to-goal proportional heading control with angle wrapping). Works on plain coordinate lists — it does not even import `grid`. |
| `src/simulation.py` | `build_world()`: assembles one complete run (map → plan → track) and returns its data as a dict. |
| `src/viewer.py` | `play()` opens a Pygame window that replays a run; `record_gif()` renders off-screen and composes the GIF with Pillow. |
| `main.py` | Entry point. Parses `--gif / --tol / --speed / --kp / --out` and calls into `src/` — it assembles, it implements nothing. |
| `practice/` | Daily implementations (`dayNN_*.py`), one file per learning step. Kept on purpose: the Git history of this folder is the build-up order of the project; `src/` is the consolidated version of the same algorithms. |
| `tools/benchmark.py` | Planner benchmark: path length, nodes expanded, runtime, success rate, heuristic comparison, plus a BFS ground-truth check. |
| `tools/pid_tuning.py` | Turns four PID parameter sets into measurable metrics (error, overshoot, rise/settling time). |
| `tools/tracking_metrics.py` | Closed-loop benchmark: plans, drives, then measures time / distance / end-point error / cross-track error, and sweeps `tol`, `speed` and `Kp` one at a time. Also writes `docs/tracking_sensitivity.png`. |
| `docs/` | `demo.gif` (one recorded run, shown at the top), `tracking_sensitivity.png` (the parameter sweeps), and `report/` — the 2-page technical report (`report.pdf`, with `report.html` as its source and the figures it embeds). |
| `requirements.txt`, `LICENSE`, `README.md` | Environment, licence, documentation. |

> The dependency direction is one-way: `grid` ← `planner` ← `simulation` → `viewer`, and `controller` depends on nothing but NumPy. Swapping the planner (e.g. adding RRT) would not touch any other module. `practice/` keeps the original day-by-day files as a record of how the code was built; `src/` is the consolidated implementation.

## Algorithms

### 1. Grid path planning — A*

**How it works.** The world is a 4-connected grid where each cell is free or blocked. A* keeps a priority queue of candidate cells ordered by

```
f(n) = g(n) + h(n)
```

- `g(n)` — cost actually paid to reach `n` (1 per step, uniform);
- `h(n)` — Manhattan distance to the goal, an estimate of the cost still to go;
- the cheapest-`f` cell is expanded next; when the goal is popped, the route is recovered by walking the `came_from` dictionary backwards.

**Why A\* and not something else.**

| Alternative | Why not (for this project) |
|---|---|
| Dijkstra (or BFS) | Same result, but expands far more cells — it has no direction preference. See the measured 1.9× difference below. |
| Best-first / greedy search | Cheaper still, but no optimality guarantee; it can be lured into dead ends by obstacles. |
| RRT / RRT* | Sampling-based, built for high-dimensional or non-holonomic spaces; on a small 2D grid the solution is noisy and far from optimal for the same effort. Planned as a *comparison* baseline, not as the main planner. |

The choice of **Manhattan distance as heuristic** is deliberate: on a 4-connected grid where each step costs 1, it never overestimates the remaining cost (admissible) and satisfies the triangle inequality (consistent), which is exactly what makes A* return an optimal path — verified against an independent BFS in `tools/benchmark.py`.

**Complexity.** With `N` free cells and a binary heap:

- time: `O(E log V)`; on a 4-connected grid `E ≈ 4N`, so `O(N log N)` in the worst case (the planner may have to expand the whole reachable region);
- space: `O(N)` for the open list, the `g` table and `came_from`.

The worst case is rare in practice: the heuristic prunes the search, which is precisely what the measurements below show.

**Measured behaviour (A\*, `h` = Manhattan).** Best of 200 runs, 10×10 grids, Windows / Python 3.13.15 (node counts and path lengths are deterministic; runtimes move ±20 % between runs, so treat the last column as indicative):

| Map | Solution | Path length | Steps | Nodes expanded (of 100) | Runtime (ms) |
|---|---|---|---|---|---|
| open grid, S(1,1) → G(8,8) | yes | 15 cells | 14 | 63 | 0.43 |
| horizontal wall (only two openings) | yes | 17 cells | 16 | 78 | 0.49 |
| vertical wall (only two openings) | yes | 17 cells | 16 | 71 | 0.45 |
| serpentine maze (two half-walls) | yes | 17 cells | 16 | 65 | 0.40 |
| goal sealed off | **no path** | — | — | 94 | 0.55 |

Every returned path equals the BFS optimum, and the unreachable case is detected rather than looping forever (`astar()` returns `None`; the caller must handle it).

**Choosing the heuristic** — the same code with only the heuristic changed (`none` = Dijkstra, `w = 2` and `w = 5` are weighted A*: not admissible, so no optimality guarantee):

| Heuristic | w | Search type | 10×10 wall | 20×20 random (25 % walls) |
|---|---|---|---|---|
| none | 0 | Dijkstra | 16 steps, 88 nodes, 0.52 ms | 38 steps, 250 nodes, 1.55 ms |
| Euclidean | 1 | admissible, weaker | 16 steps, 79 nodes, 0.53 ms | 38 steps, 161 nodes, 1.04 ms |
| **Manhattan** | **1** | admissible, consistent | 16 steps, **78 nodes**, 0.44 ms | 38 steps, **130 nodes**, 0.76 ms |
| Manhattan | 2 | not admissible | 16 steps, 20 nodes, 0.14 ms | 38 steps, 46 nodes, 0.29 ms |
| Manhattan | 5 | near-greedy | 16 steps, 17 nodes, 0.13 ms | 40 steps, 45 nodes, 0.30 ms |

Three readings from this table:

- **The heuristic is what makes A\* fast.** Dropping it (Dijkstra) expands 250 nodes on the 20×20 map where A* needs 130 — the same answer for nearly twice the work, which is the concrete reason A* was chosen.
- **Manhattan beats Euclidean here.** On a 4-connected grid Euclidean distance underestimates the true remaining cost much more (161 vs 130 nodes); Manhattan exactly matches the cost model, so it prunes harder while staying admissible and consistent, and therefore still optimal.
- **Weighting is a real trade-off, not free speed.** `w = 2` cuts the search to 46 nodes with the same path on these maps; `w = 5` also looks fine on the wall map (16 steps) but already returns 40 steps instead of 38 on the random suite — suboptimal paths are the price.

### 2. Motion control — PID

A discrete PID controller drives the plant

```
force -> acceleration -> velocity -> position        (Euler integration, dt = 0.05 s)
u = Kp·e + Ki·∫e dt + Kd·de/dt,       e = target − x
```

The tuning experiment (four parameter sets, 20 s horizon) is where the classical story shows up as numbers:

| Controller | Kp / Ki / Kd | Final position (m) | Steady-state error (m) | Overshoot | Rise time, 90 % (s) | Settling time, ±2 % (s) |
|---|---|---|---|---|---|---|
| P only | 1 / 0 / 0 | 6.167 | +3.833 | 100 % | 1.40 | never (oscillates) |
| PD | 1 / 0 / 2 | 10.000 | +0.000 | 0.0 % | 3.85 | 5.90 |
| PD + friction | 1 / 0 / 2 | 9.500 | +0.500 | 0.0 % | 4.70 | never |
| PID + friction | 1 / 0.3 / 2 | 9.988 | +0.012 | 29.7 % | 2.50 | 16.05 |

Interpretation: on a double-integrator plant, P alone is an undamped oscillator (it never converges); the D term supplies damping; a constant disturbance (friction = 0.5 N) leaves a residual error that no amount of P or D can remove; the I term integrates that residual away, at the price of some overshoot.

### 3. Heading control — go-to-goal

For a differential-drive robot the interesting part is orientation, not just position. The controller commands an angular rate proportional to the heading error:

```
θ_target = atan2(goal_y − y, goal_x − x)
e        = θ_target − θ
θ += Kp · e · dt                       # turn towards the goal
x += speed · cos(θ) · dt                # move forwards
y += speed · sin(θ) · dt                #   in the direction faced
stop when hypot(goal − pose) < tolerance
```

Measured: from (0, 0) heading 0 rad towards (5, 5), the robot reaches (4.94, 4.94) — inside the 0.1 m tolerance — in 13.95 s of simulated time; a pure heading step to 45° settles at 45.0°.

### 4. Path tracking — the closed loop

The planner returns a sequence of grid cells; the controller needs a sequence of poses. `cell_to_world` converts each cell `(row, col)` to the world point `(x, y)` at its centre (`x = col + 0.5`, `y = row + 0.5` — note that the two axes are swapped relative to how the grid reads). Those points become **waypoints**, and the go-to-goal controller from §3 drives towards them one at a time, advancing the index when it gets within `tol` of the current one.

Two things make this more than the sum of §1 and §3:

- **Heading error must be wrapped into `(-π, π]`.** Without `e = (e + π) mod 2π − π`, the accumulated heading grows without bound across a long polyline; a large error times the gain produces huge per-step turns and the robot orbits its waypoint instead of converging. Measured with the naive version: after the full 200 s time limit the robot was still on waypoint 4 of 17 and had covered 100 m going nowhere. This does not show up in a single straight-line run (§3), only once the path turns repeatedly.
- **The waypoint index must advance by exactly one.** Skipping waypoints makes the robot cut the corner between non-adjacent waypoints, i.e. leave the corridor the planner certified as collision-free. Measured: advancing the index by 2 instead of 1 drives the robot straight into the wall (it cuts through cell `(row 5, col 1)`) and leaves it 1.03 m short of the goal. The planner's safety guarantee holds only as long as the tracker honours its waypoints in order.

**Measured tracking quality.** 10×10 map, horizontal wall, A\* plans 16 steps; controller parameters as noted. Cross-track error is the distance from each trajectory sample to the planned *polyline* — see the note on why the naive "distance to nearest waypoint" is wrong, below.

| Parameter set | Time (s) | Distance (m) | End-point error (m) | Max cross-track (m) | Mean cross-track (m) |
|---|---|---|---|---|---|
| baseline: `tol` 0.05, `speed` 0.5, `Kp` 5 | 32.00 | 16.00 | 0.039 | 0.0895 | 0.0126 |
| tighter arrival: `tol` 0.02 | 32.25 | 16.13 | **0.015** | 0.0895 | 0.0161 |
| loose arrival: `tol` 0.30 | 29.80 | 14.90 | 0.289 | 0.1596 | 0.0294 |
| slow: `speed` 0.3 | 53.00 | 15.90 | 0.043 | 0.0565 | 0.0049 |
| fast: `speed` 1.5 | **11.20** | 16.80 | 0.049 | 0.2831 | 0.0711 |
| soft steering: `Kp` 2 | 33.35 | 16.67 | 0.035 | 0.2480 | 0.0632 |
| sharp steering: `Kp` 12 | 31.75 | 15.88 | 0.031 | **0.0233** | **0.0016** |

**Three readings from this table:**

- **Speed is the only knob that buys time, and it is paid for in fidelity.** `tol` 0.30→0.02 changes the run time by 8 %, while `speed` 0.3→1.5 cuts it by 79 % (53.0 → 11.2 s). The price is close to linear in speed: max cross-track grows 5× (0.057 → 0.283 m) as the robot has less time to turn between waypoints. The end-point error stays flat (~0.03–0.05 m) because the controller still converges on the final segment.
- **`Kp` is the cheapest accuracy win.** Raising the heading gain from 2 to 12 improves max cross-track 10× (0.248 → 0.023 m) at no time cost and with no instability observed in this range. It is the parameter to tune first.
- **Arrival tolerance is an accuracy knob, not a safety knob.** Tightening `tol` from 0.30 to 0.02 removes 95 % of the end-point error (0.289 → 0.015 m), but cross-track below `tol` ≈ 0.15 is unchanged at 0.0895 m — that figure is set by the heading gain and turn dynamics, not by how close the robot insists on getting before turning.

> **A metric definition that was wrong first, and worth stating.** The obvious way to score tracking is "distance from the robot to the nearest waypoint". It is wrong. Waypoints sit 1 m apart, so a robot *exactly on the planned path* is 0.5 m from the nearest waypoint half the time — the metric reports a constant ~0.49 m regardless of how the parameters are set, which looks like a plausible "half the grid spacing" error and misleads convincingly. The correct measure is the distance to the nearest **segment** of the polyline, with the projection ratio clamped to `[0, 1]` so that a point beyond a vertex measures to the vertex. Same data, corrected metric: max 0.0895 m. The wrong version was preserved as a diagnostic and is what motivated the `sweep` in `tools/tracking_metrics.py`.

Figure: `docs/tracking_sensitivity.png` (generated by the same script).

### 5. RRT (planned, not implemented)

A sampling-based planner is planned as a comparison baseline on identical maps — same start/goal, same collision checker, different search paradigm (random sampling + rewiring vs. exhaustive best-first). It will be added to the same benchmark table so the comparison is measured, not asserted.

## Environment

| Item | Version used |
|---|---|
| Python | 3.13.15 |
| NumPy | 2.5.3 |
| Matplotlib | 3.11.2 |
| Pygame | 2.6.1 |
| Pillow | 12.3.0 (GIF composition) |
| Git | 2.55.0 |
| OS tested on | Windows (x64) |

`requirements.txt` lists the dependencies.

## Usage

```bash
git clone git@github.com:ASylviaofmine/robot-nav-sim.git
cd robot-nav-sim

python -m venv .venv
.venv\Scripts\activate            # Windows PowerShell/CMD
# source .venv/bin/activate       # Linux / macOS

pip install -r requirements.txt
```

Run the whole pipeline with one command — plan a route, drive the robot along it, and open a replay window:

```bash
python main.py
# path 17 cells / 16 steps, trajectory 641 samples, time 32.00 s
```

The same run without a window, recorded straight to GIF, or with different controller parameters:

```bash
python main.py --gif               # no window; writes docs/demo.gif
python main.py --tol 0.2           # looser waypoint tolerance
python main.py --gif --speed 1.0   # twice the speed
python main.py --help              # all flags
```

Planner demo — draws a 10×10 map with a wall and the path found by A\* (Matplotlib window):

```bash
python practice/day10_basics.py
# 路径长度 = 17 格，共走 16 步
```

Closed-loop demo — plans a route and drives the robot along it, then plots the planned path against the robot's actual trajectory:

```bash
python practice/day11_tracking.py
# 用时 32.00 秒，到达 (8.50, 8.46)
# 终点误差 0.039
```

Real-time viewer — replays one recorded run in a Pygame window (press `R` to replay, close the window to quit):

```bash
python practice/day13_animation.py
# [world] 路径 17 格 / 16 步，轨迹 641 个采样点，用时 32.00 s
```

Record the GIF shown at the top of this page (off-screen rendering, no window pops up):

```bash
python practice/day14_record.py
# 抽帧完成：214 张（每 3 帧取 1 张）
# GIF 已生成：<repo>/docs/demo.gif  0.61 MB  10.7 秒
```

Reproduce the measurements in this README:

```bash
python tools/benchmark.py          # planning: path length, nodes, runtime, success rate, BFS check
python tools/pid_tuning.py         # control: PID metrics table
python tools/tracking_metrics.py   # closed loop: tracking error + tol/speed/Kp sweeps
```

All four scripts are deterministic (fixed seed 42 for the random maps) and print Markdown tables, so the numbers above can be regenerated and compared.

## Measured results

Summary of what is actually verified today:

- **Planner correctness:** on all five hand-built maps the A* path length equals an independent BFS optimum (4 solvable maps, 4/4 match); a blocked goal returns `None` instead of hanging.
- **Path well-formedness:** 4/4 hand-built paths and 17/17 random-map paths are collision-free, start at the start, end at the goal, never leave the grid, never revisit a cell, and use only 4-connected moves (no diagonal jumps).
- **Path quality:** the planner takes the optimal number of steps on every solvable case tested (14 steps on an empty 10×10 grid, 16 with a wall in the way — the Manhattan lower bound of 14 plus the detour around the wall); 17/17 random maps match the BFS optimum.
- **Scaling:** on 20×20 grids with 25 % random obstacles it expands a median of 186 / 400 cells (46 %), median runtime 1.3 ms.
- **Success rate:** 17 / 20 random 20×20 maps solved (85 %); all three failures were confirmed genuinely unreachable by BFS, i.e. zero failures caused by the planner.
- **Heuristic choice:** measured head-to-head on identical maps — Dijkstra 250 nodes vs A* 130 vs Euclidean-heuristic A* 161 (20×20 random), i.e. the Manhattan choice is justified by data, not by convention.
- **Control:** PID tuning metrics as tabulated above; the residual-error / overshoot story is reproduced numerically, not just qualitatively.
- **Closed loop:** one run now plans *and* drives — A\* route → waypoints → go-to-goal, 17 waypoints driven in order, reaching the goal in 32.00 s with a 0.039 m end-point error and 0.0895 m max cross-track error.
- **Tracking sensitivity:** measured sweeps over `tol`, `speed` and `Kp` on identical maps (tables above). Headline results: `speed` 0.3→1.5 cuts the run time 4.7× and costs 5× the cross-track error; `Kp` 2→12 improves cross-track 10× for free; `tol` controls end-point error but not path fidelity.
- **Failure modes found by measurement:** an unwrapped heading error stalls the loop at waypoint 4 of 17 (robot orbits forever), and advancing the waypoint index by more than one makes the robot cut corners and collide — both are recorded above as concrete, reproducible results rather than cautions.

Not yet measured (and therefore not claimed): path smoothness after the planned shortcutting step, controller robustness to modelled noise or sensor error, and any real-time rendering performance.

## Roadmap

Done *(Day 1 = 27 Sep 2026, Day 15 = 18 Oct 2026 — 15 working days spread over three weeks)*:

- [x] Project setup: Python + Git + GitHub, repo layout, licence, README (Day 1 · 27 Sep)
- [x] Data handling and map representation: lists/dicts, NumPy grids, Matplotlib heatmap of the map (Days 5–6 · 07 and 09 Oct)
- [x] Map as an object (`Grid`): free / wall cells, bounds checking (Day 7 · 10 Oct)
- [x] PID controller + DC-motor position simulation, with a tuning comparison (Day 8 · 11 Oct)
- [x] 2D heading control on a differential-drive model (go-to-goal) (Day 9 · 12 Oct)
- [x] A* grid planner with path reconstruction, plus a reproducible benchmark and BFS cross-check (Day 10 · 13 Oct)
- [x] Heuristic comparison (Manhattan vs Euclidean vs none) and heuristic-weight sweep, measured on identical maps (13 Oct)
- [x] English README with problem statement, algorithm rationale, complexity, environment, usage and measured results (13 Oct)
- [x] **Closed the plan-and-drive loop**: the A\* route is converted to waypoints and driven by the go-to-goal controller, with heading-wrap and waypoint-advance failure modes found and measured (Day 11 · 14 Oct)
- [x] **Tracking-error metrics**: cross-track error against the planned polyline, plus measured `tol` / `speed` / `Kp` sensitivity sweeps (Day 12 · 15 Oct)
- [x] **Pygame viewer**: replays a recorded run frame by frame — map, planned path, growing trail, robot with heading line, progress bar (Day 13 · 16 Oct)
- [x] **GIF export**: off-screen rendering to PNG frames, then composition with PIL; 641 samples decimated to 214 frames at 480 px / 128 colours → 0.61 MB (Day 14 · 17 Oct)
- [x] **Consolidated `src/` package** with one-way dependencies (`grid` / `planner` / `controller` / `simulation` / `viewer`), verified byte-identical to the pre-refactor GIF (Day 15 · 18 Oct)
- [x] **End-to-end entry point**: `python main.py` plans a route and drives the robot along it; `--gif`, `--tol`, `--speed`, `--kp` flags for headless recording and parameter experiments (Day 15 · 18 Oct)

Open:

- [ ] Add automated tests against the `src/` package
- [ ] RRT / RRT* comparison on identical maps, same benchmark table
- [ ] Path smoothing / shortcutting for smoother tracking, with the effect measured
- [ ] Model the robot as a true differential drive (wheel speeds, non-holonomic constraint) instead of the current unicycle model
- [ ] Automated tests instead of print-based checks
- [x] **Technical report**: a 2-page English PDF (`docs/report/report.pdf`) — problem, methods, the three measurement tables, both figures, limitations and references — regenerated from `report.html` with headless Chrome (Day 16 · 19 Oct)

## Limitations

- **Security guarantee is only as good as the tracker.** The planner's path is certified collision-free, but the robot follows it only if the waypoint index advances one at a time; skipping waypoints cuts corners and collides (measured — see §4). Nothing in the code currently enforces this coupling.
- **No obstacle avoidance during tracking.** The controller pursues waypoints; if the world changes after planning (a new obstacle, a displaced robot), the loop has no way to detect or replan. Open-loop with respect to the world.
- **Grid-discrete planning.** A* on a uniform 4-connected grid yields paths with 90° corners and 1-cell clearance; it ignores robot footprint, and the resulting trajectories are not physically smooth.
- **Unicycle kinematics, not differential drive.** The controller commands a heading rate and a forward speed directly. Real wheel speeds, wheelbase and the non-holonomic constraint are not modelled yet.
- **State estimation not modelled.** Perfect pose is assumed (no noise, no drift, no sensor model).
- **Planner comparison is one-sided.** The heuristic comparison is measured; the RRT comparison is still a plan.
- **Scale.** Benchmarks are 10×10 and 20×20 grids with uniform step costs; weighted terrain, larger maps and diagonal moves are untested.
- **Reproducibility caveat.** Timings are from a single Windows machine; node counts, path lengths and tracking errors are deterministic, runtimes are not.

## Next steps

1. Add automated tests against the `src/` package.
2. Add RRT to the same benchmark and report the comparison honestly.
3. Simulate the robot as a real differential drive (wheel speeds, non-holonomic constraints) and re-tune the controller.
4. Add path smoothing (shortcutting) and measure whether it improves the cross-track error reported in §4.

## License

MIT — see [LICENSE](LICENSE).
