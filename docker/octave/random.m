function r = random (name, a, b)
  % Stand-in for the Statistics Toolbox call random('Uniform', a, b).
  if (! strcmpi (name, "uniform"))
    error ("random: only 'Uniform' is supported");
  end
  r = a + (b - a) * rand ();
end
