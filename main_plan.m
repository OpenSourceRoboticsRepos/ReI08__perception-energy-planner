%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%% main_plan.m 
%%%
%%%  
%%%
%%%
%%%
%%%  2.1.2023 R.Takemura
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

clear all;
close all;

Initialize;

for i=1:1:i_rrt
    
    % sample node
    [x_s y_s] = get_rand_node(i);

    % get nearest tip state id
    nearest_id = get_nearest_state(tree, x_s, y_s);
    % set new node between nearest state and sampled node
    [x_new y_new flag] = set_new_node(nearest_id, tree, x_s, y_s);
    if flag == false
        continue
    end
    nears_id = get_near_states(tree, x_new, y_new);
    
    % get near states
    cost_new = cost_inf;
    for j=1:1:length(nears_id)
        near_id = nears_id(j);
        % smooth edge
        [S_x, S_y] = smooth(tree, near_id, x_new, y_new);
        
        % optimize velocity
        [state cost] = opt_vel(S_x, S_y, tree(near_id, 3), tree(near_id, 1), tree(near_id, 2), tree(near_id, 4));
        % cost check
        if cost < cost_new
            cost_new = cost;
            state(4) = cost;
            state(5) = near_id;
            state_new = state;
        end
    end

    % add state to tree
    if cost_new < cost_opt
        tree = [tree; state_new'];
    else
        continue;
    end
    
    % goal check
    if check_goal(state_new(1), state_new(2)) && (state_new(4) < cost_opt)
        goal_id = size(tree,1);
        cost_opt = state_new(4);
        plot_result(tree, goal_id);
    end
    
    % rewire
    id_new_state = size(tree,1);
    nears_id = nears_id(nears_id~=id_new_state);
    for j=1:1:length(nears_id)
        near_id = nears_id(j);
                
        % smooth edge
        [S_x S_y] = smooth(tree, id_new_state, tree(near_id, 1), tree(near_id, 2));
        
        % check two point boundary for velocity
        dist = calc_traj_length(S_x, S_y, state_new(1), state_new(2));       
        goal_flag = check_goal(S_x, S_y);
        % exclude initial state and vel=0 state out of goal area
        if (tree(near_id, 3) == 0) && (goal_flag == 0)
            continue
        end
        [cost E t invalid_flag] = calc_cost(state_new(3), tree(near_id, 3), dist, goal_flag);
        cost = cost + state_new(4);
        % cost check
        if(cost < tree(near_id, 4)) && invalid_flag == 0
                prev_cost = tree(near_id, 4);

                tree(near_id, 4) = cost;
                tree(near_id, 5) = id_new_state;
                tree(near_id, 6) = E;
                tree(near_id, 7) = 0; % TODO
                tree(near_id, 8) = t;

                % recursively update the child state
                tree = update_child(tree, near_id, prev_cost);
        end
    end
    
    % update goal reached trajectory
    for j=1:1:size(tree,1)
        if check_goal(tree(j,1), tree(j,2)) && (tree(j,4) < cost_opt)
            goal_id = j;
            cost_opt = tree(j, 4);
        end
    end
    
    if(mod(i,plot_step) == 0)
        plot_result(tree, goal_id);
    end
    
end

if(plot_v_E_P == 1)
    plot_v_E_P_result(tree, goal_id);
end

if(smooth_flag == 1)
   final_smoother();
end
    
function final_smoother()

    global traj_opt_x traj_opt_y
    figure(1)
    
    [S_x S_y] = spline_2D(traj_opt_x, traj_opt_y, 1, length(traj_opt_x), 100);
    plot(S_x, S_y,'b-','LineWidth', 2)
    
end

function plot_v_E_P_result(tree, goal_id)

    figure(2)
    v_list = [];
    t = [];
    E = 0;
    if goal_id ~= -1
        parent = tree(goal_id, 5);
        child = goal_id;
        while 1
            if(parent == -1)
                break
            end
            v_list = [v_list tree(child, 3)];
            t = [t tree(child, 8)];
            E = E + tree(child, 6);
            
            child = parent;
            parent = tree(child, 5);
        end
        t = cumsum(flip(t));
        plot([tree(child, 3) t], flip([v_list tree(child, 3)]),'k-','LineWidth', 2);
        hold on;
    end
    
    disp("Energy consumption = "+E/1000+" [kJ]")
    
        
    grid on;
    %xlim([0 1.5*4]);
    %ylim([0 1.5*4]);
    set(gca, 'DataAspectRatio',[2 2 1]);
    set(0,'DefaultAxesLinewidth',2); 
    set(0,'DefaultLineLinewidth',2); 
    
end

function plot_result(tree, goal_id)

    global tree_plot traj_plot traj_opt_x traj_opt_y
    figure(1)

    hold on;
    
    delete(tree_plot);
    tree_plot = [];
    for j=1:1:size(tree,1)
        parent = tree(j, 5);
        if(parent~=-1)
            [S_x S_y] = smooth(tree, parent, tree(j, 1), tree(j, 2));
            hold on;
            tree_plot = [tree_plot plot( [tree(parent,1) S_x], [tree(parent,2) S_y],'k-','LineWidth', 2)];
            hold on;
            %plot(S_x(end),S_y(end),'ko','Markersize', mksize);
            hold on;
        end
    end
    
    if goal_id ~= -1
        delete(traj_plot);
        traj_plot = [];
        
        traj_opt_x = [];        
        traj_opt_y = [];
    
        parent = tree(goal_id, 5);
        child = goal_id;
        while 1
            if(parent == -1)
                break
            end
            [S_x S_y] = smooth(tree, parent, tree(child, 1), tree(child, 2));
            traj_opt_x = [traj_opt_x tree(child, 1)];
            traj_opt_y = [traj_opt_y tree(child, 2)];
            
            traj_plot = [traj_plot plot( [tree(parent,1) S_x], [tree(parent,2) S_y],'r-','LineWidth', 2)];
            hold on;
            
            child = parent;
            parent = tree(child, 5);
        end
        traj_opt_x = [traj_opt_x tree(child, 1)];
        traj_opt_y = [traj_opt_y tree(child, 2)];
    end
    
    %mesh(x,y,z,z,'FaceAlpha','1.0','LineStyle','none','FaceColor','interp');
    grid on;
    %xlim([0 1.5*4]);
    %ylim([0 1.5*4]);
    set(gca, 'DataAspectRatio',[2 2 1]);
    set(0,'DefaultAxesLinewidth',2); 
    set(0,'DefaultLineLinewidth',2); 

end

function [x_s y_s] = get_rand_node(sample_num)
    
    global mid_x mid_y d_g_0 xg yg goal_bias
    
    x_s = random('Uniform',mid_x-d_g_0,mid_x+d_g_0);
    y_s = random('Uniform',mid_y-d_g_0,mid_y+d_g_0);

    
    if mod(sample_num, goal_bias) == 0
        x_s = xg;
        y_s = yg;
    end
end

function [x_new y_new flag] = set_new_node(near_id, tree, x_s, y_s)
    global edge map_x map_y
    
    dist = sqrt((tree(near_id, 1)-x_s)^2+(tree(near_id, 2)-y_s)^2);
    % steer
    x_new = tree(near_id, 1) + edge*(x_s - tree(near_id, 1))/dist;
    y_new = tree(near_id, 2) + edge*(y_s - tree(near_id, 2))/dist;
    % check range 
    if((x_new < 0) || (x_new > map_x) || (y_new < 0) || (y_new > map_y))
        flag = false;
    elseif (isempty(find(tree(:,1)==x_new))==0) && (isempty(find(tree(:,2)==y_new))==0)
        flag = false;
    else
        flag = true;
    end
end

function flag = check_angle(rx0, ry0, rx1, ry1)
    % this function is possibly effective for convergence ?
    flag = 1;
end

function nearest_id = get_nearest_state(tree, x, y)
    dist=1234567;
    nears_id = [];
    
    for j=1:1:size(tree,1)
        tmp_dist = sqrt((tree(j, 1)-x)^2+(tree(j, 2)-y)^2);
        if(dist > tmp_dist) 
            parent_id = tree(j,5);
            if parent_id ~= -1
                if check_angle((x-tree(j, 1)), (y-tree(j, 2)), (x-tree(parent_id, 1)), (y-tree(parent_id, 2)))                
                    dist = tmp_dist;
                    nearest_id = j;
                end
            else
                dist = tmp_dist;
                nearest_id = j;
            end
        end
    end
end

function nears_id = get_near_states(tree, x, y)
    nears_id = [];
    global near_bias
    near_th = near_bias * (log(length(tree))/length(tree))^0.5;
    
    for j=1:1:size(tree,1)
        tmp_dist = sqrt((tree(j, 1)-x)^2+(tree(j, 2)-y)^2);
        if(near_th > tmp_dist)
            nears_id = [nears_id j];
        end
    end
end

function [S_x S_y] = smooth(tree, near_id, x_new, y_new)
    
    global step_num
    
    parent_near_id = tree(near_id, 5);
    if parent_near_id == -1
        x_ctl = [tree(near_id, 1) x_new]; 
        y_ctl = [tree(near_id, 2) y_new];
        
        id_init = 1;
    else
        x_ctl = [tree(parent_near_id, 1) tree(near_id, 1) x_new];
        y_ctl = [tree(parent_near_id, 2) tree(near_id, 2) y_new];
        
        id_init = 2;
    end
    
    [S_x S_y] = spline_2D(x_ctl, y_ctl, id_init, id_init+1, step_num);
    
    S_x = S_x(2:end);
    S_y = S_y(2:end);
    
    % check if curve includes goal area
    [flag id] = check_goal(S_x, S_y);
    if flag
        S_x = S_x(1:id);
        S_y = S_y(1:id);
        return
    end
end

function [S_x S_y] = spline_2D(x_ctl, y_ctl, id_0, id_1, step_num)
    
    t = [0,cumsum(sqrt(diff(x_ctl).^2 + diff(y_ctl).^2))];
    x_seq = pchip(t,x_ctl);
    y_seq = pchip(t,y_ctl);
    tp = linspace(t(id_0),t(id_1),step_num);
    S_x = ppval(x_seq,tp);
    S_y = ppval(y_seq,tp);
end

function [state_opt cost_opt] = opt_vel(S_x, S_y, v_cur, x_cur, y_cur, cost_cur)
    
    global v_min v_max v_step
    
    dist = calc_traj_length(S_x, S_y, x_cur, y_cur);
    last_xy_id = size(S_x,2);
    
    % optimize velocity
    if check_goal(S_x, S_y)
        v_opt = 0;
        [cost_tmp E_opt t_opt invalid_flag] = calc_cost(v_cur, v_opt, dist, 1);
        cost_opt = cost_tmp + cost_cur;      
    else
        vel_cand = [v_min:v_step:v_max];
        v_opt = vel_cand(1);
        cost_opt = inf;
        E_opt = 0;
        t_opt = 0;

        for i=1:1:length(vel_cand)
            v_tmp = vel_cand(i);

            [cost_tmp E t invalid_flag] = calc_cost(v_cur, v_tmp, dist, 0);
            
            if invalid_flag
                continue
            end
            
            cost_tmp = cost_tmp + cost_cur;
            if cost_tmp < cost_opt
                cost_opt = cost_tmp;
                v_opt = v_tmp;
                E_opt = E;
                t_opt = t;
            end
        end
    end
    
    state_opt = [[S_x(last_xy_id) S_y(last_xy_id)] v_opt -1 -1 E_opt 0 t_opt ]';
    
end

function [cost E t invalid_flag] = calc_cost(v_cur, v_tmp, dist, goal_flag)
    
    invalid_flag = 0;
    [E_acc_dec dist_acc_dec t_acc_dec] = f_p_acc_dec(v_cur, v_tmp);

    if goal_flag == 1
        E = E_acc_dec;
        t = t_acc_dec;
    else
        if dist_acc_dec > dist
               invalid_flag = 1;
        end
        E = E_acc_dec + f_p_v(v_tmp, dist-dist_acc_dec);
        t = t_acc_dec + (dist-dist_acc_dec)/v_tmp;        
    end
    
    % TODO
    cost = E; 
end

function tree = update_child(tree, parent_id, prev_cost_parent)

    childs_id = find(tree(:,5)==parent_id);
    if isempty(childs_id) == 0
        for i=1:1:length(childs_id)
            child_id = childs_id(i);
            cost_diff = tree(child_id, 4) - prev_cost_parent;
            prev_cost_child = tree(child_id, 4);
            tree(child_id, 4) = tree(parent_id, 4) + cost_diff;
            
            tree = update_child(tree, child_id, prev_cost_child);
        end  
    else
        tree = tree;
    end
end

function dist= calc_traj_length(S_x, S_y, x_cur, y_cur)

    dist = sqrt((S_x(1)-x_cur)^2+(S_y(1)-y_cur)^2);
    for i=1:1:length(S_x)-1    
        delta_d = sqrt((S_x(i+1)-S_x(i))^2+(S_y(i+1)-S_y(i))^2);
        dist = dist + delta_d;
    end
    
end
function [flag id] = check_goal(S_x, S_y)

    global xg yg goal_diff

    for i=1:1:length(S_x)
        dist = sqrt((S_x(i)-xg)^2+(S_y(i)-yg)^2);
        if dist < goal_diff
            flag = 1;
            id = i;
            return
        else
            id = 0;
            flag = 0;
        end
    end
end

% EOF ------------------------------------------------------------

