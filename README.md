# UAV Cooperative Task

A MATLAB simulation of cooperative search, target assignment, and camera-based tracking. Four UAVs first search a shared area, then split up to follow moving targets. Each UAV plans its flight path and camera-gimbal motion separately using nonlinear model predictive control.

[Quick start](#quick-start) · [Mission walkthrough](#mission-walkthrough) · [Scenario settings](#scenario-settings) · [Code guide](#code-guide) · [References](#references)

<p align="center">
  <a href="Demo/A15.mp4"><img src="Demo/A15.gif" width="100%" alt="Top-down view of UAV trajectories and camera coverage" /></a><br />
  <a href="Demo/A15.mp4">2D coverage and trajectories</a>
</p>

<p align="center">
  <a href="Demo/A16.mp4"><img src="Demo/A16.gif" width="100%" alt="3D view of UAV flight paths and obstacles" /></a><br />
  <a href="Demo/A16.mp4">3D flight paths</a>
</p>

Select either preview to open the full-resolution MP4. These recordings illustrate a separate mission scenario from the four-UAV demo below.

## Quick start

Clone the `Jan_V` branch.

```bash
git clone --branch Jan_V --single-branch https://github.com/LiuZhenchang/UAV_Cooperative_Task.git
cd UAV_Cooperative_Task
```

Use MATLAB R2023b or later with Optimization Toolbox, Global Optimization Toolbox (`particleswarm`), and Statistics and Machine Learning Toolbox (`pdist2`). Set MATLAB's **Current Folder** to the directory containing [run_demo.m](run_demo.m). Save your work before starting, as the demo clears the workspace and closes figures.

Leave `demo_index = 1` in the launcher. Run these commands in the MATLAB Command Window.

```matlab
rng(42, 'twister')
run_demo
```

The launcher sets the MATLAB path. Avoid adding the entire repository recursively because several scenarios define functions with identical names.

Watch the search plot update every 10 steps. After the search, the Command Window lists the UAV–target assignments. When tracking finishes, [Plot_UAV_Animation.m](Function_Plot/Plot_UAV_Animation.m) replays both phases in one figure. The display switches from cumulative search coverage to the cameras' fields of view.

## Mission walkthrough

1. **Search for 100 steps.** Four UAVs exchange information within communication range and update grid maps of target probability and uncertainty. The five targets remain stationary during this phase.
2. **Assign targets once.** [GetDistance.m](Function_TA/GetDistance.m) computes horizontal distances between UAVs and targets. [TaskAllocation.m](Function_TA/TaskAllocation.m) uses `matchpairs` to minimize the total assignment cost. With four UAVs and five targets, one target remains unassigned.
3. **Track for 150 steps.** The targets start moving. Each UAV optimizes its flight controls and gimbal rates to follow its assigned target. The simulation records vehicle states and projected camera footprints for replay.

To inspect a completed run, enter the following commands in the same MATLAB workspace.

```matlab
disp(ta_sorted)  % Columns are UAV index and target index
Plot_UAV_Animation(map, GS, UAV_Coordinate, TAR, OBS)
```

| Target probability | Search uncertainty |
| --- | --- |
| [![Target probability over time](Demo/A9a.gif)](Demo/A9a.mp4) | [![Search uncertainty over time](Demo/A9c.gif)](Demo/A9c.mp4) |

See the [saved trajectory plot](Demo/Demo1/results/UAV_Trajectory.png) alongside the [Demo 1 results](Demo/Demo1/results/). Individual runs may differ because the optimizer uses random samples.

## Scenario settings

Edit [Demo/Demo1/demo1.m](Demo/Demo1/demo1.m) to change the default mission. For example, vary `property.uav.com_distance` while keeping the random seed fixed to compare coverage under different communication ranges.

| Parameter | Default | MATLAB setting |
| --- | --- | --- |
| Horizontal search area | 1,600 × 800 m | `map.x_min`, `map.x_max`, `map.y_min`, `map.y_max` |
| Altitude range | 0–250 m | `map.z_min`, `map.z_max` |
| Grid cell width | 5 m | `map.grid_size` |
| UAVs / targets / stationary obstacles | 4 / 5 / 6 | `property.uav.num`, `property.tar.num`, `property.obs.num` |
| Communication range | 160 m | `property.uav.com_distance` |
| Sampling interval | 1 s | `time.delta` |
| Search / tracking steps | 100 / 150 | `time.step_max`, `tracking_step` |

The default configuration uses [Init_UAV.m](Demo/Demo1/Init_UAV.m), [Init_TAR.m](Demo/Demo1/Init_TAR.m), and [Init_OBS.m](Demo/Demo1/Init_OBS.m). Keep their entries consistent with the object counts. The tracking loop expects an assignment for every UAV.


## Code guide

| Component | Where to start |
| --- | --- |
| Scenario setup and vehicle initialization | [Demo](Demo/) and [Function_Initiate](Function_Initiate/) |
| Search control and vehicle dynamics | [UAV_Companion_Computer.m](Function_System/UAV_Companion_Computer.m) and [Function_System](Function_System/) |
| Camera footprint and map updates | [Function_Search](Function_Search/) and [Function_Communication](Function_Communication/) |
| Search optimization | [UAV planner](Function_Genetic_Algorithm/RH_PSO_UAV.m) and [gimbal planner](Function_Genetic_Algorithm/RH_PSO_GIMBAL.m) |
| Tracking optimization | [UAV planner](Function_Genetic_Algorithm/UAV_PSO_tracking.m) and [gimbal planner](Function_Genetic_Algorithm/GIMBAL_PSO_tracking.m) |
| Objective functions and plots | [Function_Objective](Function_Objective/) and [Function_Plot](Function_Plot/) |

The default demo calls the PSO routines in `Function_Genetic_Algorithm/`. The [genetic algorithm implementation](Function_Genetic_Algorithm/RH_GA.m) and [multi_ga_search](multi_ga_search/) are separate from this execution path.

## References

Ning Sun and Zhenchang Liu, “Event-triggered hybrid model predictive control for multi-target search and tracking by UAV swarms,” manuscript under revision for the *Journal of the Franklin Institute*.

```bibtex
@unpublished{sun_event_triggered_mpc,
  author = {Sun, Ning and Liu, Zhenchang},
  title  = {Event-triggered hybrid model predictive control for multi-target search and tracking by {UAV} swarms},
  note   = {Manuscript under revision for the Journal of the Franklin Institute}
}
```

## License

See the [GNU General Public License, version 3](LICENSE).
