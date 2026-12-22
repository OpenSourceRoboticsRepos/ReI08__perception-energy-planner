classdef RRTStarOct < RRTStarFast
  % RRTStarFast with do_plan in C++ (pe_plan.cc). Same samples from rand, same
  % tree as the authors' do_plan; see check_equivalence.m.
  methods
    function obj = RRTStarOct (map, uav_spec)
      obj = obj@RRTStarFast (map, uav_spec);
    end

    function [tree, goal_id] = do_plan (obj, tree, n_iter, goal_bias)
      if (nargin < 3)
        n_iter = obj.i_rrt;
      end
      if (nargin < 4)
        goal_bias = obj.goal_bias;
      end
      s = obj.uav_spec;
      p = struct ("map_x", obj.map.map_x, "map_y", obj.map.map_y, "xg", obj.xg, "yg", obj.yg, ...
                  "mid_x", obj.mid_x, "mid_y", obj.mid_y, "dist_2g", obj.dist_2g, "edge", obj.edge, ...
                  "goal_diff", obj.goal_diff, "near_bias", obj.near_bias, "goal_bias", goal_bias, ...
                  "step_num", obj.step_num, "a_E", obj.a_E, "a_P", obj.a_P, "P_max", obj.P_max, ...
                  "v_step", s.v_step, "k_min", round (s.v_min / s.v_step), "theta_num", s.theta_num, ...
                  "r_lo", s.lidar_min_range - 1, "r_hi", s.lidar_max_range + 1, "rad_min", s.RAD_MIN, ...
                  "d_theta", s.DELTA_THETA, "d_rad", s.DELTA_RAD);
      [tree, goal_id] = pe_plan (tree, rand (2, n_iter), [obj.fp_x, obj.fp_y], p, ...
                                 obj.T_E, obj.T_d, obj.T_t, obj.T_pv, obj.T_fim);
    end
  end
end
