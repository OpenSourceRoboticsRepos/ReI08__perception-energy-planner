%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% main_plan.m 
%%%
%%%  
%%%
%%%
%%%
%%% 2.10.2023 R.Takemura
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

clear all;
close all;

uav_spec = UAVSpec();
map = Map(250, 250, 'imageMap.png', uav_spec);
map.gen_pq_map(map.map);

planner = RRTStarClass(map, uav_spec);
tree = planner.initRRT(30, 30, 0, 230, 230);
[tree goal_id] = planner.do_plan(tree);
planner.final_smoother(tree, goal_id);
planner.plot_v_E_P_result(tree, goal_id);


return

% EOF ------------------------------------------------------------

