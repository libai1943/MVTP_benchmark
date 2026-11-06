# Multi-vehicle trajectory planning in cluttered spaces

[Download ZIP](https://github.com/libai1943/MVTP_benchmark/archive/refs/heads/main.zip) · [Getting started](#solve-one-case-first) · [Guide](#inside-the-solver) · [Citation](#citation)

How can sixteen car-like robots trade places when there is little room to pass? This repository brings together **100 multi-vehicle planning cases**, a MATLAB/CasADi solver and a visualizer. You can run a single encounter, inspect where vehicles interact, then evaluate another planner against the same start poses, goal poses and obstacles.

![Case 51 animation from the repository](resources/animation_case_51.gif)

*Case 51. Each color follows one vehicle as the fleet negotiates a shared workspace.*

## Solve one case first

Use MATLAB with Navigation Toolbox for the path objects and grid A* fallback, and make `wrapToPi` available for heading normalization. The original distribution lists **Windows x64 and Intel macOS**. Download a compatible CasADi MATLAB build with IPOPT and extract its contents so the package directory is `casadi/+casadi` under the repository root. The supplied settings use MUMPS. To use MA27 with a compatible HSL installation, change the value paired with 'linear_solver' in `ModelParams.solver_options` from 'mumps' to 'ma27' in [GetModelParams.m](params/GetModelParams.m). [CasADi downloads](https://web.casadi.org/get/) · [HSL for IPOPT](https://www.hsl.rl.ac.uk/ipopt/) · [CasADi HSL setup](https://github.com/casadi/casadi/wiki/Obtaining-HSL)

From the repository root:

```matlab
addpath('util','params','visualization','casadi')
mvtp = LoadMVTP('cases', 1);        % Change to an integer from 1 to 100
[solution, metrics] = SolveMVTP(mvtp);
disp(metrics)
if ~isempty(solution)
    VisualizeInitialGuess(mvtp, solution(:,:,1), solution(:,:,2), solution(:,:,3))
end
```

A nonempty solution is a **vehicle × sample × channel** array. The seven channels are `x, y, theta, v, phi, a, omega`. For example, `solution(3,:,4)` is the speed profile of vehicle 3. An empty solution is a recorded failure to find an accepted trajectory within the iteration budget. Keep it in the denominator when reporting success rates.

## Inside the solver

| Component | Input → result |
| --- | --- |
| [`LoadMVTP`](util/LoadMVTP.m) | Reads `profiles` and `obstacles` from a numbered MAT file. The first six profile entries give start and goal poses. The first three obstacle entries give circle center and radius. |
| [`GenerateInitialGuess`](GenerateInitialGuess.m) | Searches individual routes with the compiled Hybrid A* implementation. A grid A* fallback handles search errors. The routes are resampled and receive initial state and control profiles. |
| [`IdentifyHomotopyClass`](IdentifyHomotopyClass.m) | Selects nearby vehicle pairs and obstacles, partitions the vehicles, then solves group subproblems within trust regions. It records constraint counts, partitions and solver flags at each pass. |
| [`CalculateLocalOptimum`](CalculateLocalOptimum.m) | Refines all vehicles together. The local optimizer updates the common duration and checks vehicle overlap before returning a solution. |
| [`GetModelParams`](params/GetModelParams.m) | Sets the fleet and obstacle counts, workspace, discretization, iteration limit and IPOPT options. The defaults are 16 vehicles, 8 obstacles, 100 samples and a 10-iteration budget. |
| [`CountMVTP`](util/CountMVTP.m) | Collects saved case results into a CSV for analysis. |

## Run and interpret the benchmark

[`RunBenchmark.m`](RunBenchmark.m) includes both a graphical example and a loop over cases 1–100. For a batch-only experiment, run its **Initialize** and **Benchmark** sections from MATLAB and first ensure the destination exists with `mkdir(fullfile('results','benchmark'))`. Each case writes `results/benchmark/<id>.mat` with `solution` and `metrics`. The final summary is `benchmark_result.csv`. Use a separate results directory or working copy to retain each experiment.

| CSV columns | Interpretation |
| --- | --- |
| `name`, `iter`, `ready` | Input/result filename, recorded iteration count and whether `solution` was nonempty. |
| `tf`, `obj` | Maneuver duration and objective. Filter on `ready` for quality comparisons. The collector uses zero when a field is absent. |
| `time` | The solver's `metrics.total_time`. During group optimization, the code accumulates the **maximum** group solver time per iteration to represent ideal parallel execution. Measure elapsed time around `SolveMVTP` separately for end-to-end timing. |

For a fair comparison, preserve the case ID, `nv`, `nobs`, discretization and solver options. `LoadMVTP` selects the leading rows according to those parameters, so changing the fleet size also changes the task being solved.

## Citation

Please cite **both papers** when using these codes for simulation results in a new publication.

1. Yakun Ouyang, Bai Li, Youmin Zhang, Tankut Acarman, Yuqing Guo and Tantan Zhang. “Fast and Optimal Trajectory Planning for Multiple Vehicles in a Nonconvex and Cluttered Environment: Benchmarks, Methodology, and Experiments.” *2022 International Conference on Robotics and Automation (ICRA)*, pp. 10746–10752, 2022. [DOI](https://doi.org/10.1109/ICRA46639.2022.9812126)
2. Bai Li, Yakun Ouyang, Youmin Zhang, Tankut Acarman, Qi Kong and Zhijiang Shao. “Optimal Cooperative Maneuver Planning for Multiple Nonholonomic Robots in a Tiny Environment via Adaptive-Scaling Constrained Optimization.” *IEEE Robotics and Automation Letters* 6(2), pp. 1511–1518, 2021. [DOI](https://doi.org/10.1109/LRA.2021.3056346)

Copyright © 2022 Yakun Ouyang and Bai Li. See the [repository license](LICENSE) and the notices in individual files.
