classdef RRTStarFast < RRTStarClass
  % RRTStarClass with its inner loops replaced by vector code and tables.
  % do_plan, initRRT, smooth, spline_2D and update_child are the authors'; the
  % results function is repeated here without its plot. The tables are filled
  % with the authors' own model functions on the velocity grid of the planner
  % (0 : 0.5 : 10 m/s).
  properties
    vel        # velocity grid
    T_E        # acceleration energy, distance and time, (v_cur, v_tmp)
    T_d
    T_t
    T_pv       # energy per metre
    T_fim      # 6 x velocities x grids
  end

  methods
    function obj = RRTStarFast (map, uav_spec)
      obj = obj@RRTStarClass (map, uav_spec);
      uav_spec.gen_cgg ();
      obj.vel = 0:uav_spec.v_step:uav_spec.v_max;
      n = numel (obj.vel);
      E = d = t = zeros (n);
      pv = zeros (1, n);
      fim = zeros (6, n, numel (uav_spec.x_cgg));
      for i = 1:n
        for j = 1:n
          [E(i,j), d(i,j), t(i,j)] = uav_spec.f_p_acc_dec (obj.vel(i), obj.vel(j));
        end
        pv(i) = uav_spec.f_p_v (obj.vel(i), 1);
        fim(:,i,:) = uav_spec.fim_terms (uav_spec.x_cgg, uav_spec.y_cgg, obj.vel(i));
      end
      obj.T_E = E;
      obj.T_d = d;
      obj.T_t = t;
      obj.T_pv = pv;
      obj.T_fim = fim;
    end

    function [cost, E, PQ, total_t] = plot_v_E_P_result (obj, tree, goal_id)
      % Totals of the authors' function without the plot; its messages join
      % strings with +, which Octave has not.
      E = PQ = total_t = 0;
      k = goal_id;
      while (tree(k,5) != -1)
        E = E + tree(k,6);
        PQ = PQ + tree(k,7) * tree(k,8);
        total_t = total_t + tree(k,8);
        k = tree(k,5);
      end
      cost = tree(goal_id,4);
    end

    function k = vel_id (obj, v)
      k = round (v / obj.uav_spec.v_step) + 1;
    end

    function nearest_id = get_nearest_state (obj, tree, x, y)
      [~, nearest_id] = min ((tree(:,1) - x) .^ 2 + (tree(:,2) - y) .^ 2);
    end

    function nears_id = get_near_states (obj, tree, x, y)
      n = length (tree);
      near_th = obj.near_bias * (log (n) / n) ^ 0.5;
      nears_id = find (near_th > sqrt ((tree(:,1) - x) .^ 2 + (tree(:,2) - y) .^ 2)).';
    end

    function [flag, id] = check_goal (obj, S_x, S_y)
      id = find (sqrt ((S_x - obj.xg) .^ 2 + (S_y - obj.yg) .^ 2) < obj.goal_diff, 1);
      flag = ! isempty (id);
      if (! flag)
        id = 0;
      end
    end

    function m = fim_sums (obj, S_x, S_y)
      % 6 x velocities x points: FIM entries summed over the true grids
      m = zeros (6, numel (obj.vel), numel (S_x));
      for i = 1:numel (S_x)
        ids = obj.uav_spec.grid_ids (obj.fp_x - S_x(i), obj.fp_y - S_y(i));
        if (! isempty (ids))
          m(:,:,i) = sum (obj.T_fim(:,:,ids), 3);
        end
      end
    end

    function [cost, E, PQ, t, bad] = cost_from (obj, m, kc, k, dist, goal_flag)
      bad = 0;
      E = obj.T_E(kc,k);
      t = obj.T_t(kc,k);
      if (! goal_flag)
        rest = dist - obj.T_d(kc,k);
        if (rest < 0)
          bad = 1;
          cost = E = PQ = t = 0;
          return;
        end
        E = E + rest * obj.T_pv(k);
        t = t + rest / obj.vel(k);
      end
      E = E / 1000.0;
      C_E = min (E / t / obj.P_max, 1) * t;
      if (t == 0)
        C_E = NaN;    # 0/0 in the original, which then never wins a comparison
      end
      np = size (m, 3);
      f = zeros (1, np);
      for i = 1:np
        f(i) = UAVSpecFast.min_eig (m(:,k,i));
      end
      PQ = mean (f);
      cost = obj.a_E * C_E + obj.a_P * t / max (PQ, 1);
    end

    function [cost, E, PQ, t, bad] = calc_cost (obj, S_x, S_y, v_cur, v_tmp, dist, goal_flag)
      kc = obj.vel_id (v_cur);
      k = obj.vel_id (v_tmp);
      if (goal_flag != 1 && obj.T_d(kc,k) > dist)
        bad = 1;
        cost = E = PQ = t = 0;
        return;
      end
      m = obj.fim_sums (S_x, S_y);
      [cost, E, PQ, t, bad] = obj.cost_from (m, kc, k, dist, goal_flag == 1);
    end

    function [state_opt, cost_opt] = opt_vel (obj, S_x, S_y, v_cur, x_cur, y_cur, cost_cur)
      dist = obj.calc_traj_length (S_x, S_y, x_cur, y_cur);
      [goal_flag, id] = obj.check_goal (S_x, S_y);
      kc = obj.vel_id (v_cur);
      if (goal_flag)
        v_opt = 0;
        m = obj.fim_sums (S_x(1:id), S_y(1:id));
        [c, E_opt, PQ_opt, t_opt] = obj.cost_from (m, kc, 1, dist, true);
        cost_opt = c + cost_cur;
      else
        id = numel (S_x);
        v_opt = obj.uav_spec.v_min;
        cost_opt = Inf;
        E_opt = PQ_opt = t_opt = 0;
        m = obj.fim_sums (S_x, S_y);
        for k = obj.vel_id (obj.uav_spec.v_min):numel (obj.vel)
          [c, E, PQ, t, bad] = obj.cost_from (m, kc, k, dist, false);
          if (! bad && c + cost_cur <= cost_opt)
            cost_opt = c + cost_cur;
            v_opt = obj.vel(k);
            E_opt = E;
            PQ_opt = PQ;
            t_opt = t;
          end
        end
      end
      state_opt = [S_x(id), S_y(id), v_opt, -1, -1, E_opt, PQ_opt, t_opt]';
    end
  end
end
