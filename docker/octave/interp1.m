function yi = interp1 (x, y, xi, method, extrap)
  % Shadows Octave's interp1 for the two calls used by UAVSpec.m:
  % 'pchip' and 'makima' with 'extrap'. Like MATLAB, unsorted x is sorted first
  % (Octave's pchip refuses it) and the end cubics are used for extrapolation.
  if (nargin != 5 || ! strcmp (extrap, "extrap"))
    error ("interp1 shim: only (x, y, xi, method, 'extrap') is supported");
  end
  [x, order] = sort (x(:).');
  y = y(:).';
  y = y(order);
  switch (method)
    case "pchip"
      pp = pchip (x, y);
    case "makima"
      pp = makima_pp (x, y);
    otherwise
      error ("interp1 shim: method %s is not supported", method);
  end
  yi = reshape (ppval (pp, xi), size (xi));
end

function pp = makima_pp (x, y)
  % Modified Akima piecewise cubic Hermite interpolation (MATLAB 'makima').
  h = diff (x);
  d = diff (y) ./ h;
  a = 2 * d(1) - d(2);
  b = 2 * d(end) - d(end-1);
  e = [2*a - d(1), a, d, b, 2*b - d(end)];
  w = abs (diff (e)) + abs (e(1:end-1) + e(2:end)) / 2;
  w1 = w(3:end);      # weight of the left slope
  w2 = w(1:end-2);    # weight of the right slope
  s = (w1 .* e(2:end-2) + w2 .* e(3:end-1)) ./ (w1 + w2);
  s(w1 + w2 == 0) = 0;
  c = (3 * d - 2 * s(1:end-1) - s(2:end)) ./ h;
  g = (s(1:end-1) + s(2:end) - 2 * d) ./ h .^ 2;
  pp = mkpp (x, [g(:), c(:), s(1:end-1)(:), y(1:end-1)(:)]);
end
