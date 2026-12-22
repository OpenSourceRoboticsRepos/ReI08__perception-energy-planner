function direct_line ()
  % Diagnostic for the Direct row of Table II: the same planner when every
  % sample is the goal, which gives a straight line without randomness.
  for s = 1:2
    name = {"imageMap.png", "imageMap2.png"}{s};
    spec = UAVSpecFast (12, 6);
    pl = RRTStarOct (Map (250, 250, fullfile (getenv ("PE_SRC"), "maps", name), spec), spec);
    t0 = pl.initRRT (30, 30, 0, 230, 230, 0);
    [tree, goal_id] = pl.do_plan (t0, 300, 1);
    [~, E, PQ, t] = pl.plot_v_E_P_result (tree, goal_id);
    printf ("[line] scenario %d: energy %.2f kJ, quality %.0f, time %.1f s\n", s, E, PQ, t);
  end
end
