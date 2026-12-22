classdef UAVSpecFast < UAVSpec
  % Same results as UAVSpec (checked by check_equivalence.m), written with
  % vector operations because the loops take hours per plan in Octave.
  methods
    function obj = UAVSpecFast (theta_num, rad_num)
      obj = obj@UAVSpec (theta_num, rad_num);
    end

    function ids = grid_ids (obj, p_x, p_y)
      % Ids of the CGG grids with a feature point, in order of appearance.
      r = sqrt (p_x .^ 2 + p_y .^ 2);
      k = r <= obj.lidar_max_range + 1 & r >= obj.lidar_min_range - 1;
      r = r(k);
      angle = atan2 (p_y(k), p_x(k));
      neg = angle < 0;
      angle(neg) = angle(neg) + 2.0 * pi;
      theta_id = round (angle / obj.DELTA_THETA);
      wrap = theta_id >= obj.theta_num;
      theta_id(wrap) = theta_id(wrap) - obj.theta_num;
      near = 1 + round ((r - obj.RAD_MIN) / obj.DELTA_RAD) * obj.theta_num + theta_id;
      n = numel (near);
      first = zeros (1, obj.theta_num * obj.rad_num);
      first(near(n:-1:1)) = n:-1:1;     # the last write is the first appearance
      ids = find (first);
      [~, order] = sort (first(ids));
      ids = ids(order);
    end

    function [gx, gy] = check_grid (obj, p_x, p_y)
      ids = obj.grid_ids (p_x, p_y);
      gx = obj.x_cgg(ids);
      gy = obj.y_cgg(ids);
    end

    function m = fim_terms (obj, x, y, v)
      % 6 x n: entries 11 21 31 22 32 33 of the FIM of each grid point.
      x = x(:).';
      y = y(:).';
      n = numel (x);
      h = sqrt (x .^ 2 + y .^ 2);
      h_p = sqrt ((x + obj.dx) .^ 2 + y .^ 2);
      h_m = sqrt ((x - obj.dx) .^ 2 + y .^ 2);
      [mu, sm] = obj.f_motion_unc ([v, v + obj.dv, v - obj.dv]);
      sd = reshape (obj.f_dist_unc ([h, h_p, h_m]), n, 3).';
      s = sqrt (sm(1) ^ 2 + sd(1,:) .^ 2);
      ds = (sqrt (sm(1) ^ 2 + sd(2,:) .^ 2) - sqrt (sm(1) ^ 2 + sd(3,:) .^ 2)) / (2 * obj.dx);
      dv_s = (sqrt (sm(2) ^ 2 + sd(1,:) .^ 2) - sqrt (sm(3) ^ 2 + sd(1,:) .^ 2)) / (2 * obj.dv);
      J1 = [x ./ h; y ./ h; repmat((mu(2) - mu(3)) / (2 * obj.dv), 1, n)];
      J2 = [ds; ds; dv_s];
      a = [1 2 3 2 3 3];
      b = [1 1 1 2 2 3];
      m = J1(a,:) .* J1(b,:) ./ s .^ 2 + J2(a,:) .* J2(b,:) ./ (2 * s .^ 4);
    end

    function f = calc_fim (obj, x, y, v)
      f = 0;
      if (! isempty (x))
        f = UAVSpecFast.min_eig (sum (obj.fim_terms (x, y, v), 2));
      end
    end
  end

  methods (Static)
    function f = min_eig (m)
      f = min (abs (eig (m([1 2 3; 2 4 5; 3 5 6]))));
    end
  end
end
