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


plan_num = 4;
theta_num = [8 ];%[4 6 8 10 12 14 18 9  6  4];
rad_num =   [4 ];%[2 3 4  5  6  7  4 8 12 18];    

for j=1:1:length(rad_num)
    uav_spec = UAVSpec(theta_num(j), rad_num(j));
    map = Map(250, 250, 'imageMap.png', uav_spec);
    %map.gen_pq_map(map.map);
    planner = RRTStarClass(map, uav_spec);
    planner.plot_flag = 0;

    cost_l = [];
    E_l = [];
    PQ_l = [];
    t_l = [];
    comp_t = [];

    for i=1:1:plan_num
        disp("Repeat num.: "+i)
        
        t_s = tic;
        tree = planner.initRRT(30, 30, 0, 230, 230);
        [tree goal_id] = planner.do_plan(tree);
        t_e = toc(t_s);
        if goal_id ~= -1
            [cost E PQ t] = planner.plot_v_E_P_result(tree, goal_id);
            cost_l = [cost_l cost];
            E_l = [E_l E];
            PQ_l = [PQ_l PQ];
            t_l = [t_l t];
            comp_t = [comp_t t_e];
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
    disp("ave. comp. time: "+ mean(comp_t))
    disp("std. comp. time: "+ std(comp_t))    
end

if goal_id ~= -1
    planner.final_smoother(tree, goal_id);
    planner.plot_v_E_P_result(tree, goal_id);
end

% EOF ------------------------------------------------------------

