function summary ()
  % Mean and standard deviation per scenario and planner next to Table II,
  % and the pass criterion that was fixed before the first run.
  out = getenv ("PE_OUT");
  files = glob (fullfile (out, "trial_*.csv"));
  D = zeros (numel (files), 9);
  for i = 1:numel (files)
    D(i,:) = dlmread (files{i});
  end
  names = {"Direct", "HPQ", "Proposed"};
  alphas = [0 1000 4];
  % paper values: [scenario 1; scenario 2], columns Direct HPQ Proposed
  E_ref = [20.5 36.5 27.4; 20.5 32.0 24.7];
  E_pm = [0 1.5 0.6; 0 4.6 0.6];
  Q_ref = [0.9 10.5 2.6; 0.1 9.4 1.7] * 1e3;
  Q_pm = [0 1.1 0.3; 0 3.0 1.6] * 1e3;
  ok = true;
  within = 0;
  E = Q = zeros (2, 3);
  printf ("[result] scenario planner   trials goal  energy [kJ] (paper)              quality [1e3] (paper)\n");
  for s = 1:2
    for p = 1:3
      R = D(D(:,1) == s & D(:,2) == alphas(p),:);
      good = R(R(:,4) == 1,:);
      E(s,p) = mean (good(:,6));
      Q(s,p) = mean (good(:,7));
      e_ok = abs (E(s,p) - E_ref(s,p)) <= max (0.10 * E_ref(s,p), E_pm(s,p));
      q_ok = abs (Q(s,p) - Q_ref(s,p)) <= max ([0.25 * Q_ref(s,p), Q_pm(s,p), 50]);
      within = within + e_ok + q_ok;
      ok = ok && e_ok && q_ok && rows (good) == rows (R) && rows (R) > 0;
      printf ("[result] %d        %-9s %5d %5d  %5.1f +- %3.1f (%4.1f +- %3.1f) %-4s  %6.2f +- %4.2f (%4.1f +- %3.1f) %s\n", ...
              s, names{p}, rows (R), rows (good), E(s,p), std (good(:,6)), E_ref(s,p), E_pm(s,p), verdict (e_ok), ...
              Q(s,p) / 1e3, std (good(:,7)) / 1e3, Q_ref(s,p) / 1e3, Q_pm(s,p) / 1e3, verdict (q_ok));
    end
    order = E(s,1) < E(s,3) && E(s,3) < E(s,2) && Q(s,1) < Q(s,3) && Q(s,3) < Q(s,2);
    printf ("[result] scenario %d: Direct < Proposed < HPQ in energy and quality: %s\n", s, verdict (order));
    ok = ok && order;
  end
  printf ("[result] %d of 12 table cells within tolerance\n", within);
  if (ok)
    printf ("[demo] RESULT: PASS\n");
  else
    printf ("[demo] RESULT: FAIL\n");
    exit (1);
  end
end

function s = verdict (x)
  s = {"no", "ok"}{1 + x};
end
