function run_trials (worker, workers)
  % Table II of the paper: 2 maps x alpha_P = 0, 1000, 4 x PE_TRIALS seeds.
  % Each worker takes every workers-th job and writes one CSV and one path file
  % per job in PE_OUT.
  src = getenv ("PE_SRC");
  out = getenv ("PE_OUT");
  trials = str2double (getenv ("PE_TRIALS"));
  seed0 = str2double (getenv ("PE_SEED0"));
  maps = {"imageMap.png", "imageMap2.png"};
  alphas = [0, 1000, 4];
  job = 0;
  for seed = seed0 + (1:trials)
    for s = 1:2
      for a = alphas
        job = job + 1;
        if (mod (job, workers) != worker)
          continue;
        end
        one_trial (src, out, maps{s}, s, a, seed);
      end
    end
  end
end

function one_trial (src, out, map_name, s, a, seed)
  persistent planners = cell (1, 2);
  if (isempty (planners{s}))
    spec = UAVSpecFast (12, 6);
    planners{s} = RRTStarOct (Map (250, 250, fullfile (src, "maps", map_name), spec), spec);
    planners{s}.plot_flag = 0;
  end
  planner = planners{s};
  tic ();
  rand ("twister", seed);
  tree = planner.initRRT (30, 30, 0, 230, 230, a);
  [tree, goal_id] = planner.do_plan (tree);
  cost = E = PQ = t = NaN;
  if (goal_id != -1)
    [cost, E, PQ, t] = planner.plot_v_E_P_result (tree, goal_id);
    path = [];
    k = goal_id;
    while (k != -1)
      path = [tree(k,[1 2 3 6 7 8]); path];
      k = tree(k,5);
    end
    dlmwrite (fullfile (out, sprintf ("path_s%d_a%d_%02d.csv", s, a, seed)), path, "precision", 8);
  end
  fid = fopen (fullfile (out, sprintf ("trial_s%d_a%d_%02d.csv", s, a, seed)), "w");
  fprintf (fid, "%d,%d,%d,%d,%.6f,%.6f,%.6f,%.6f,%d\n", s, a, seed, goal_id != -1, cost, E, PQ, t, rows (tree));
  fclose (fid);
  printf ("[trial] scenario %d alpha_P %4d seed %2d: goal %d, energy %.2f kJ, quality %.0f, time %.1f s, %d nodes (%.0f s)\n", ...
          s, a, seed, goal_id != -1, E, PQ, t, rows (tree), toc ());
end
