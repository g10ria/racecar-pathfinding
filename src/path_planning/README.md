# Path Planning: Planning + Pure Pursuit Control

Given a destination, plan a collision-free path through a known occupancy grid map and drive
the car along it. This package covers both halves of that problem:

- **Path planning** — search-based (A*, BFS) and sampling-based (RRT) planners that turn a
  start pose, goal pose, and `OccupancyGrid` map into a drivable path.
- **Pure pursuit control** — a trajectory-tracking controller that follows a planned or
  hand-built path by chasing a lookahead point along it.

Paired with the [`localization`](../localization) package for real-time pose estimates, this
package can plan and drive a route through the Stata basement map end to end.

![example_path.png](media%2Fexample_path.png)

## Topics

The RViz buttons are set up to publish to the following topics:

- "2D Nav Goal" → `/goal_pose`
- "2D Pose Estimate" → `/initialpose`
- "Publish Point" → `/clicked_point`

## Path Planning (`path_planning/trajectory_planner.py`)

Listens for a goal pose published by RViz and plans a path from the car's current position
(ground-truth `/odom`, or `/pf/pose/odom` from the particle filter once localization is
running). Trajectories are published as `geometry_msgs/PoseArray` on `/trajectory/current`,
and visualized on the `/planned_trajectory/path`, `/planned_trajectory/start_point`, and
`/planned_trajectory/end_pose` topics.

Test with:

```bash
ros2 launch path_planning sim_plan.launch.xml
```

This uses the parameters in `config/sim/sim_config.yaml`. The `/map` topic only publishes
once, so the simulator may need to be re-run after this launch file depending on your setup.
Three example trajectories from a reference solution are provided in `example_trajectories/`
for comparison — load them with `launch/debug/load_trajectory.launch.xml`.

### Search-based vs. sampling-based planning

Search-based planning (A*, Dijkstra's, BFS) discretizes the problem into a graph and searches
it — complete (guaranteed to find a solution if one exists, or correctly report none), but
paying for that guarantee in computation time. [This is a good comparison of A*, Dijkstra's, and BFS.](https://www.redblobgames.com/pathfinding/a-star/introduction.html)

Sampling-based planning (RRT, RRT*, PRM) builds a tree/roadmap by randomly sampling the
continuous state space — probabilistically complete (solution probability → 1 as time → ∞),
fast, but can produce unusual-looking or inefficient paths.

### Search domains

*Grid space* — a discretized grid of states. Small enough state space that search terminates
even with a weak heuristic, but paths don't consider driving feasibility and can be made up of
many small segments. [A few grid-space search variants.](http://movingai.com/astar-var.html)

*Circle space* — a non-grid search space based on circles, generating sparse piecewise-linear
paths that can approximately honor nonholonomic driving constraints
([kinodynamic motion](https://ieeexplore.ieee.org/stamp/stamp.jsp?arnumber=7353741),
[non-holonomic motion](https://mediatum.ub.tum.de/doc/1283837/826052.pdf)). Prone to getting
stuck expanding dead ends without a hack to force circles away from already-explored regions
(at the cost of optimality guarantees).

### The occupancy map

The map arrives as an [`OccupancyGrid`](http://docs.ros.org/en/melodic/api/nav_msgs/html/msg/OccupancyGrid.html)
on `/map`, with a flat `data` array of per-cell occupancy values. To convert a real-world point
to a pixel index: multiply by `msg.info.resolution`, then apply the rotation/translation from
`msg.info.origin`. Reshaping `data` into a `(height, width)` matrix `grid`, index as
`grid[v, u]` (row-major, indices swapped).

### Morphological dilation

Search algorithms tend to cut corners tightly while minimizing distance/time — collision-free
in the grid representation, but infeasible for a car with real dimensions, and hard for pure
pursuit to track cleanly. Dilating obstacles before planning (e.g. with
[`skimage.morphology.dilation`](http://scikit-image.org/docs/dev/api/skimage.morphology.html?highlight=dilation#dilation))
keeps the planner away from cells that are technically open but too close to a wall.

![Stata Basement Dilated](./media/MorphDilationLab6.jpg)

*Provided basement map (left) and eroded map (right). Disk element, 10px radius.*

### Motion heuristics

Euclidean distance is the simplest heuristic but ignores vehicle dynamics and intervening
obstacles. [Dubins curves](https://en.wikipedia.org/wiki/Dubins_path) better estimate
nonholonomic motion; running a cheaper search (e.g. Dijkstra's) on the grid as a heuristic can
avoid paths that ignore obstacles, at some added computational cost
([source](http://ai.stanford.edu/~ddolgov/papers/dolgov_gpp_stair08.pdf)).

## Pure Pursuit (`path_planning/trajectory_follower.py`)

Follows a trajectory published on `/trajectory/current` (`PoseArray`). Since path coordinates
are in the map frame, tracking requires a working pose estimate — either ground-truth odometry
in simulation, or `/pf/pose/odom` from [`localization`](../localization) in the integrated system.

The controller:
1. Finds the trajectory segment closest to the car (vectorized over all segments each timestep).
2. From that segment, searches forward along the path for the intersection between the
   lookahead circle (center = car position, radius = lookahead distance) and the trajectory,
   handling edge cases like segments with two intersection points.
3. Steers toward that lookahead point.

References: [Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm."](https://www.ri.cmu.edu/pub_files/pub3/coulter_r_craig_1992_1/coulter_r_craig_1992_1.pdf)

Varying the lookahead distance changes tracking behavior — longer lookaheads for long,
low-curvature stretches, shorter lookaheads for tight curvature (a common tuning knob,
especially if speed also varies).

A minimal safety controller (`path_planning/car_safety_controller.py`) e-stops the car if a
LIDAR reading falls below a stopping distance threshold.

### Trajectory utilities (`path_planning/utils.py`)

Utility functions for building/loading/visualizing piecewise-linear trajectories (`LineTrajectory`
class), so planning and pure pursuit can be developed and tested independently.

- **Trajectory builder** — `ros2 launch path_planning build_trajectory.launch.xml`, then use
  "Publish Point" in RViz (needs ≥3 points to save). Saves a timestamped `.traj` file and
  visualizes it on `/built_trajectory/path`.
- **Trajectory loader** — `ros2 launch path_planning load_trajectory.launch.xml` with the
  `.traj` path set in the launch file. Publishes once, to `/loaded_trajectory/path` (add
  visualization topics before the first load).

`/loaded_trajectory/path`, `/built_trajectory/path`, and `/planned_trajectory/path` are purely
for visualization — pure pursuit tracks `/trajectory/current`. `LineTrajectory.toPoseArray()` /
`.fromPoseArray()` convert between the internal representation and `PoseArray` messages.

## Integration

With both planning and pure pursuit working, run them together in real time:

```bash
# ground-truth odometry, no particle filter
ros2 launch path_planning sim_plan_follow.launch.xml

# with the particle filter for pose estimation
ros2 launch path_planning pf_sim_plan_follow.launch.xml
```

Both use `config/sim/sim_config.yaml` / `config/sim/pf_sim_config.yaml`. Click a start pose
("2D Pose Estimate") and a goal ("2D Nav Goal") in RViz to plan and drive a route.
