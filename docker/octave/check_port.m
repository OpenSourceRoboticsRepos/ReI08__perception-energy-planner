function check_port (s, a, seed)
  % Full-length check: the authors' do_plan (5000 iterations, vector leaf
  % functions of RRTStarFast) against the C++ do_plan, same seed. Minutes per call.
  name = {"imageMap.png", "imageMap2.png"}{s};
  spec = UAVSpecFast (12, 6);
  map = Map (250, 250, fullfile (getenv ("PE_SRC"), "maps", name), spec);
  A = RRTStarFast (map, spec);
  B = RRTStarOct (map, spec);
  A.plot_flag = 0;
  t0 = A.initRRT (30, 30, 0, 230, 230, a);
  B.initRRT (30, 30, 0, 230, 230, a);
  rand ("twister", seed);
  tic ();
  [ta, ga] = A.do_plan (t0);
  sa = toc ();
  rand ("twister", seed);
  tic ();
  [tb, gb] = B.do_plan (t0);
  sb = toc ();
  assert (size (ta), size (tb));
  assert (ga, gb);
  d = max (max (abs (ta - tb) ./ max (abs (ta), 1)));
  printf ("[port] scenario %d alpha_P %d seed %d: %d nodes, goal node %d, largest relative difference %.2g (%.0f s and %.1f s)\n", ...
          s, a, seed, rows (ta), ga, d, sa, sb);
  if (d > 1e-6)
    exit (1);
  end
end
