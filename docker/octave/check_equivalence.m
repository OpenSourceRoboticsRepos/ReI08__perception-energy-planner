% Compare the vector and C++ code with the authors' loops on both maps.
% 1) FIM and cost functions at random positions and velocities;
% 2) the whole planner, same random seed, with the iteration count of a
%    temporary copy of RRTStarClass.m reduced (PE_EQ_ITER, default 8).
% Reports the largest differences.
src = getenv ("PE_SRC");
n_iter = str2double (getenv ("PE_EQ_ITER"));
if (isnan (n_iter))
  n_iter = 8;
end
tmp = tempname ();
mkdir (tmp);
txt = fileread (fullfile (src, "RRTStarClass.m"));
txt = strrep (txt, "i_rrt = 5000;", sprintf ("i_rrt = %d;", n_iter));
fid = fopen (fullfile (tmp, "RRTStarClass.m"), "w");
fputs (fid, txt);
fclose (fid);
old = cd (tmp);     # the current folder comes before the load path
worst = 0;
for name = {"imageMap.png", "imageMap2.png"}
  slow_s = UAVSpec (12, 6);
  fast_s = UAVSpecFast (12, 6);
  map = Map (250, 250, fullfile (src, "maps", name{1}), slow_s);
  slow = RRTStarClass (map, slow_s);
  fast = RRTStarFast (map, fast_s);
  assert (slow.i_rrt, n_iter);
  slow.plot_flag = 0;
  fast.plot_flag = 0;
  t0 = slow.initRRT (30, 30, 0, 230, 230, 4);
  fast.initRRT (30, 30, 0, 230, 230, 4);
  printf ("[check] %s: %d feature points\n", name{1}, numel (slow.fp_x));
  assert (isequal (slow.fp_x, fast.fp_x) && isequal (slow.fp_y, fast.fp_y));
  rand ("twister", 1);
  e = 0;
  for i = 1:30
    S = 5 + 240 * rand (2, 3);
    v0 = 0.5 * randi ([0 20]);
    v1 = 0.5 * randi ([2 20]);
    a = cell (1, 5);
    b = cell (1, 5);
    d = 60 * rand ();
    [a{:}] = slow.calc_cost (S(1,:), S(2,:), v0, v1, d, 0);
    [b{:}] = fast.calc_cost (S(1,:), S(2,:), v0, v1, d, 0);
    a = double ([a{:}]);
    b = double ([b{:}]);
    e = max (e, max (abs (a - b) ./ max (abs (a), 1)));
    g1 = slow_s.calc_fim (slow_s.x_cgg(1:i), slow_s.y_cgg(1:i), v1);
    g2 = fast_s.calc_fim (fast_s.x_cgg(1:i), fast_s.y_cgg(1:i), v1);
    e = max (e, abs (g1 - g2) / max (abs (g1), 1));
  end
  printf ("[check] %s: cost and FIM functions, largest relative difference %.2g\n", name{1}, e);
  rand ("twister", 7);
  tic ();
  A = slow.do_plan (t0);
  ta = toc ();
  rand ("twister", 7);
  tic ();
  B = fast.do_plan (t0);
  tb = toc ();
  assert (size (A), size (B));
  oct = RRTStarOct (map, fast_s);
  oct.initRRT (30, 30, 0, 230, 230, 4);
  rand ("twister", 7);
  C = oct.do_plan (t0);
  assert (size (A), size (C));
  p = max (max (max (abs (A - B), abs (A - C)) ./ max (abs (A), 1)));
  printf ("[check] %s: planner, %d iterations, %d nodes, largest relative difference %.2g (%.1f s and %.2f s)\n", ...
          name{1}, n_iter, rows (A), p, ta, tb);
  worst = max ([worst, e, p]);
end
delete (fullfile (tmp, "RRTStarClass.m"));
cd (old);
rmdir (tmp);
if (worst < 1e-6)
  printf ("[check] EQUIVALENT\n");
else
  printf ("[check] DIFFERENT\n");
  exit (1);
end
