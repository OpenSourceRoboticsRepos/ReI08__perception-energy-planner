# CLAUDE.md

Perception-and-energy-aware RRT* for a UAV with LiDAR (Takemura and Ishigami, ICRA 2024), in MATLAB.
The planner chooses path and speed; its cost is alpha_E * energy + alpha_P * time / (smallest
eigenvalue of the Fisher information matrix, FIM).

## Files

- `main_plan.m`: example (scenario 1, alpha_P = 4), with figures.
- `Map.m`: reads `maps/*.png` (pixels equal to 0 are feature points; 1 pixel = 1 m), FIM map.
- `UAVSpec.m`: energy model, LiDAR uncertainty model, circular grid graph (CGG), FIM.
- `RRTStarClass.m`: RRT* with pchip smoothing and speed choice; `initRRT(x0,y0,v0,xg,yg,a_P)`,
  `do_plan`, `plot_v_E_P_result` (energy, quality, time).
- MATLAB toolbox calls: `binaryOccupancyMap` (Navigation), `random` (Statistics).

## Docker (added for the replication; GNU Octave 9.4, CPU only)

    docker build -t osrr/rei08__perception-energy-planner:demo .
    docker run --rm --cpus=3 osrr/rei08__perception-energy-planner:demo

- `docker/run_demo.sh`: Table II (default) or `PE_MODE=check|port|fim|line`.
- `docker/octave/binaryOccupancyMap.m`, `random.m`, `interp1.m`: stand-ins (`makima`, unsorted `pchip`).
- `UAVSpecFast.m`, `RRTStarFast.m`: vector versions of the inner loops, authors' `do_plan`.
- `pe_plan.cc`, `RRTStarOct.m`: C++ `do_plan` with the same samples.
- `check_equivalence.m`, `check_port.m`: comparisons with the authors' code.
- `run_trials.m`, `summary.m`: trials, table and pass criterion. `fim_maps.m`, `direct_line.m`: extras.

The authors' files are not changed.
