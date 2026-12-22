---
venue: ICRA
year: 2024
repo: ReI08__perception-energy-planner
url: https://gitlab.com/ReI08/perception-energy-planner
commit: 875234d
paper: Perception-and-Energy-aware Motion Planning for UAV using Learning-based Model under Heteroscedastic Uncertainty
languages: MATLAB (run with GNU Octave 9.4), C++ port of the planner loop
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/octave/ (toolbox stand-ins, vector and C++ versions, equivalence checks, trials, summary)
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: bundled (two 250 m x 250 m map images)
demo: "Table II of the paper: 2 scenarios x 3 weights (Direct, HPQ, Proposed) x 20 RRT* trials of 5000 iterations; energy and perception quality against the paper"
run_command: docker build -t osrr/rei08__perception-energy-planner:demo . && docker run --rm --cpus=3 osrr/rei08__perception-energy-planner:demo
result: partial
result_detail: "Table II (MATLAB simulation) reproduced in Octave: 12 of 12 cells within the pre-set tolerance in two runs of 20 trials (seeds 1-20 and 21-40); Proposed 27.4 and 25.1 kJ vs paper 27.4 and 24.7 kJ, quality 2.45e3 and 1.70e3 vs 2.6e3 and 1.7e3; the planner loop is a C++ port that gives the same tree as the authors' do_plan; the Gazebo experiment is not released"
fixes: "binaryOccupancyMap and random stand-ins (Navigation and Statistics toolboxes); interp1 stand-in with makima and unsorted pchip data; vector versions of the inner loops and C++ port of do_plan because the loops take hours per plan in Octave, both checked against the authors' code; results function repeated without its plot because Octave cannot join text and numbers with +"
image_size: 4.3 GB
build_minutes: 1
work_minutes: 45
date: "2026-12-22"
---

## Summary

The repository holds the MATLAB planner behind the paper's first experiment: an RRT* that chooses path
and speed of a UAV, trading energy against the quality of LiDAR localisation (smallest eigenvalue of the
Fisher information matrix, FIM). It runs here in GNU Octave, without MATLAB. All 12 cells of Table II are
within the tolerance fixed before the first run, in two independent sets of 20 trials per cell.
The FIM maps also agree with the authors' figures. Because the authors' loops are very slow in Octave,
the trials use a C++ port of the planner loop, which gives the same tree as the authors' `do_plan`.

## Repository

- GitLab `ReI08/perception-energy-planner`, commit 875234d. No licence file.
- `main_plan.m` (example), `Map.m`, `UAVSpec.m` (energy, LiDAR uncertainty, FIM), `RRTStarClass.m` (planner).
- `maps/imageMap.png` and `maps/imageMap2.png` are scenarios 1 and 2 of the paper (Fig. 6a, 6b).
- The learned energy and uncertainty models are included as tables in `UAVSpec.m`; nothing is trained.
- The Gazebo / ROS experiment (Section IV-B, Fig. 7) is not in the repository.

## Steps

### Pass criterion (written 2026-12-22, before the first run)

Target: Table II of the paper (MATLAB-based simulation; Direct alpha_P=0, HPQ alpha_P=1000, Proposed alpha_P=4;
two scenarios, 20 trials each; energy in kJ and perception quality).
PASS needs all of:
1. each of the 6 mean energies within max(10 % of the paper mean, the paper's +-);
2. each of the 6 mean perception qualities within max(25 % of the paper mean, the paper's +-, 0.05e3 rounding of the table);
3. in both scenarios energy Direct < Proposed < HPQ and perception quality Direct < Proposed < HPQ;
4. every trial reaches the goal region.

### What was done

1. Paper read from arXiv 2309.14272 (text and page image of Table II). The weights, the speed range and the
   CGG size in the code are those of Table I. Start (30, 30) and goal (230, 230) are those of `main_plan.m`; they
   were used for scenario 2 as well, where Fig. 6 (d) shows the same places.
2. Toolbox functions replaced in `docker/octave/`: `binaryOccupancyMap`, `random('Uniform', ...)`, and `interp1`
   (Octave has no `makima`, and its `pchip` refuses the unsorted speeds in `UAVSpec.f_p_v`, which MATLAB sorts).
   The occupied pixels were counted independently with Python: 1856 and 2249, the same as in Octave.
3. The authors' loops are too slow in Octave: 8 planner iterations took 61 s and 166 s (the planner does 5000).
   `UAVSpecFast.m` and `RRTStarFast.m` replace the inner loops by vector code and keep the authors' `do_plan`;
   `pe_plan.cc` is `do_plan` in C++, with the same random samples.
4. Checks of these versions (`check.log`, `port.log`):
   - authors' functions against the fast ones, 30 random cases per map, and the whole planner for
     8 iterations (a temporary copy of their class with only `i_rrt` lowered): relative differences
     up to 6e-16 (`PE_MODE=check`);
   - authors' `do_plan` on the vector functions against the C++ port, all 5000 iterations, three cases
     (scenario 1 with alpha_P 4 and 0, scenario 2 with alpha_P 1000): same number of nodes (2067, 2716, 2670),
     same goal node, relative differences up to 5e-10 (`PE_MODE=port`, 4 to 5 minutes per case).
5. First trial attempt stopped in the authors' `plot_v_E_P_result`: `operator +: nonconformant arguments`
   (`"Flight time = "+total_t+" [s]"`). The sums are repeated in `RRTStarFast.m` without the plot.
   The final figure (`final_smoother`) also stops in Octave, in `colorbar`; no figure is drawn by the demo.
6. FIM maps compared with the authors' figures before the trials (next section).
7. Table II run with seeds 1-20, then again with seeds 21-40. One trial per cell (seed 1) had been run
   before, to test the port; the criterion was already written and did not change.
   After the second run only comments and `check_equivalence.m` were edited (its first version picked up the
   wrong copy of the class in the image) and the image was rebuilt.

All containers ran with `--cpus=3` and without GPU, on a host shared with other jobs, so times are indicative.

## Result

First run (seeds 1-20):

```
[demo] 20 trials per scenario and weight, 3 processes, output in /out
[result] scenario planner   trials goal  energy [kJ] (paper)              quality [1e3] (paper)
[result] 1        Direct       20    20   22.0 +- 0.3 (20.5 +- 0.0) ok      1.01 +- 0.12 ( 0.9 +- 0.0) ok
[result] 1        HPQ          20    20   38.0 +- 1.5 (36.5 +- 1.5) ok     10.71 +- 0.98 (10.5 +- 1.1) ok
[result] 1        Proposed     20    20   27.4 +- 1.0 (27.4 +- 0.6) ok      2.45 +- 0.26 ( 2.6 +- 0.3) ok
[result] scenario 1: Direct < Proposed < HPQ in energy and quality: ok
[result] 2        Direct       20    20   22.0 +- 0.3 (20.5 +- 0.0) ok      0.15 +- 0.21 ( 0.1 +- 0.0) ok
[result] 2        HPQ          20    20   31.2 +- 4.2 (32.0 +- 4.6) ok      8.41 +- 2.83 ( 9.4 +- 3.0) ok
[result] 2        Proposed     20    20   25.1 +- 1.2 (24.7 +- 0.6) ok      1.70 +- 0.20 ( 1.7 +- 1.6) ok
[result] scenario 2: Direct < Proposed < HPQ in energy and quality: ok
[result] 12 of 12 table cells within tolerance
[demo] RESULT: PASS
```

Paper against both runs, mean +- standard deviation over 20 trials (the paper does not say what its +- is):

| Scenario | Planner | Energy paper [kJ] | seeds 1-20 | seeds 21-40 | Quality paper [1e3] | seeds 1-20 | seeds 21-40 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | Direct | 20.5 | 22.0 +- 0.3 | 21.9 +- 0.3 | 0.9 | 1.01 +- 0.12 | 0.99 +- 0.09 |
| 1 | HPQ | 36.5 +- 1.5 | 38.0 +- 1.5 | 37.4 +- 2.4 | 10.5 +- 1.1 | 10.71 +- 0.98 | 10.34 +- 1.30 |
| 1 | Proposed | 27.4 +- 0.6 | 27.4 +- 1.0 | 27.4 +- 1.0 | 2.6 +- 0.3 | 2.45 +- 0.26 | 2.42 +- 0.27 |
| 2 | Direct | 20.5 | 22.0 +- 0.3 | 21.9 +- 0.3 | 0.1 | 0.15 +- 0.21 | 0.08 +- 0.12 |
| 2 | HPQ | 32.0 +- 4.6 | 31.2 +- 4.2 | 30.3 +- 4.1 | 9.4 +- 3.0 | 8.41 +- 2.83 | 8.11 +- 2.80 |
| 2 | Proposed | 24.7 +- 0.6 | 25.1 +- 1.2 | 24.8 +- 0.6 | 1.7 +- 1.6 | 1.70 +- 0.20 | 1.75 +- 0.18 |

Paper values: Table II. Ours: `run1.log`, `run2.log`. All 240 trials reached the goal region.

**The Direct row.** RRT* with alpha_P = 0 needs 7 % more energy than the paper's 20.5 kJ, which has no
spread. When every sample is the goal (a straight line, no randomness; `PE_MODE=line`) the same code gives
20.54 kJ in both scenarios, with quality 784 and 51. Did the authors compute the Direct row on a straight line
and not with random samples? The numbers and Fig. 6 suggest it; not confirmed.

**FIM maps** (scenario 1, colours of the authors' figures read back as values; 14884 points):

| Figure | Speed | Correlation | Largest value, authors | Largest value, ours |
| --- | --- | --- | --- | --- |
| `doc/maps_fim_value.png` | 1 m/s | 0.974 | 11.7 | 12.0 |
| `doc/maps_fim_value.png` | 4 m/s | 0.989 | 332 | 328 |
| `doc/maps_fim_value.png` | 7 m/s | 0.989 | 41.2 | 40.9 |
| `doc/maps_fim_value.png` | 10 m/s | - (flat) | 0.7 | 0.6 |

The background of `doc/plan_result_map1.png` fits our map at 4 m/s (median difference 5.8 where the value is
above 20) better than at 5 m/s (22.3), while the caption of Fig. 6 and `Map.m` say 5 m/s. It is only the
background of the figure and does not affect Table II.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ReI08__perception-energy-planner.git
cd ReI08__perception-energy-planner
docker build -t osrr/rei08__perception-energy-planner:demo .
docker run --rm --cpus=3 osrr/rei08__perception-energy-planner:demo                      # Table II, about 5 min
docker run --rm --cpus=3 -e PE_SEED0=20 osrr/rei08__perception-energy-planner:demo       # seeds 21-40
docker run --rm --cpus=3 -e PE_MODE=check osrr/rei08__perception-energy-planner:demo     # fast code = authors' code
docker run --rm --cpus=3 -e PE_MODE=port osrr/rei08__perception-energy-planner:demo      # full-length check
docker run --rm --cpus=3 -e PE_MODE=line osrr/rei08__perception-energy-planner:demo      # straight line
```

On a host whose default runtime is `nvidia`, add `-e NVIDIA_VISIBLE_DEVICES=void`. For the CSV files (results,
paths, FIM maps with `PE_MODE=fim`) add `-e PE_OUT=/out -v <dir>:/out`, with `<dir>` writable by any user.

## Limitations / notes

- Only the MATLAB experiment (Table II, Fig. 6) is reproduced. The Gazebo / ROS experiment (Fig. 7: 22.3 kJ,
  4.8 m final error) and the flight data behind the learned models are not released.
- The trials run the C++ port, not the authors' `do_plan` itself. The full-length check covers three cases; the
  authors' code with its own inner loops was compared for 8 iterations only, because of its speed in Octave.
- MATLAB itself was not used. The random numbers differ from the authors', whose seeds are not given.
- In the code, a segment that ends in the goal region counts only the energy and time of braking, not its
  length (`calc_cost` with `goal_flag == 1`). This is kept, since it is part of the published numbers.
- `main_plan.m` runs one trial with alpha_P = 4 on scenario 1; the 20 trials, the other weights and
  scenario 2 come from the paper's text and are set in `docker/octave/run_trials.m`.

## Reviewer note (main session, 2026-12-22)

- Checked against `run1.log`, `run2.log`, `check.log`, `port.log` and Table II of the paper: all values agree, both runs have 12 of 12 cells within the tolerance, and the port gives the same number of nodes and the same goal node as `do_plan` in the three full-length cases.
- **Changed from `success` to `partial`**, for consistency with the other replications: the paper's second experiment (Gazebo, Fig. 7) is not released and was not run, and the trials of the table use our C++ port of the planner loop; the authors' own loops were compared directly for 8 of the 5000 iterations only.
- Within that scope this is a close reproduction: Table II of the paper is confirmed, except that the Direct row uses 7 % more energy, as explained above.
