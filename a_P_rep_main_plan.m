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
set(0,'DefaultAxesFontSize', 18, 'DefaultAxesFontName', 'Arial');%フォント
set(0,'DefaultAxesLinewidth',2); %枠の太さ
set(0,'DefaultLineLinewidth',2); %グラフの太さ

uav_spec = UAVSpec();
map = Map(250, 250, 'imageMap.png', uav_spec);
map.gen_pq_map(map.map);

plan_num = 20;
a_P_l = [4];%[0.25 16];%[4 1000];%[0.25 1 4 16 1000];
planner = RRTStarClass(map, uav_spec);

for j=1:1:length(a_P_l)
    cost_l = [];
    E_l = [];
    PQ_l = [];
    t_l = [];

    for i=1:1:plan_num
        disp("Repeat num.: "+i)

        tree = planner.initRRT(30, 30, 0, 230, 230, a_P_l(j));
        [tree goal_id] = planner.do_plan(tree);

        if goal_id ~= -1
            [cost E PQ t] = planner.plot_v_E_P_result(tree, goal_id);
            cost_l = [cost_l cost];
            E_l = [E_l E];
            PQ_l = [PQ_l PQ];
            t_l = [t_l t];
        end
    end
    disp("ave. cost: "+ mean(cost_l))
    disp("std. cost: "+ std(cost_l))
    disp("ave. E: "+ mean(E_l))
    disp("std. E: "+ std(E_l))
    disp("ave. PQ: "+ mean(PQ_l))
    disp("std. PQ: "+ std(PQ_l))
    disp("ave. flight time: "+ mean(t_l))
    disp("std. flight time: "+ std(t_l))    
end

if goal_id ~= -1
    planner.final_smoother(tree, goal_id);
    planner.plot_v_E_P_result(tree, goal_id);
end

% EOF ------------------------------------------------------------

