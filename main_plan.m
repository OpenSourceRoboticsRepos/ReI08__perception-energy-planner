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
        [state cost] = opt_vel(S_x, S_y, tree(near_id, 3), tree(near_id, 1), tree(near_id, 2));
        cost = cost + tree(near_id, 4);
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
    dist = sqrt((state_new(1)-xg)^2+(state_new(2)-yg)^2);
    if dist < goal_diff && state_new(4) < cost_opt
        goal_id = size(tree,1);
        cost_opt = state_new(4);
        %plot_result(tree, goal_id);
    end
    
    % rewire
    id_new_state = size(tree,1);
    nears_id = nears_id(nears_id~=id_new_state);
    for j=1:1:length(nears_id)
        near_id = nears_id(j);
                
        % smooth edge
        [S_x S_y] = smooth(tree, id_new_state, tree(near_id, 1), tree(near_id, 2));
        
        % optimize velocity
        [state cost] = opt_vel(S_x, S_y, state_new(3), state_new(1), state_new(2));
        cost = cost + state_new(4);
        % cost check
        if(cost < tree(near_id, 4)) 
            prev_cost = tree(near_id, 4);
            tree(near_id, 4) = cost;
            tree(near_id, 5) = id_new_state;
            
            % recursively update the child state
            tree = update_child(tree, near_id, prev_cost);
        end
    end
    
    % update goal reached trajectory
    for j=1:1:size(tree,1)
        dist = sqrt((tree(j,1)-xg)^2+(tree(j,2)-yg)^2);
        if dist < goal_diff && tree(j,4) < cost_opt
            goal_id = j;
            cost_opt = tree(j, 4);
        end
    end
    
    if(mod(i,plot_step) == 0)
        plot_result(tree, goal_id);
    end
    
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

function plot_result(tree, goal_id)

    global tree_plot traj_plot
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
    
        parent = tree(goal_id, 5);
        child = goal_id;
        while 1
            if(parent == -1)
                break
            end
            [S_x S_y] = smooth(tree, parent, tree(child, 1), tree(child, 2));

            traj_plot = [traj_plot plot( [tree(parent,1) S_x], [tree(parent,2) S_y],'r-','LineWidth', 2)];
            hold on;
            
            child = parent;
            parent = tree(child, 5);
        end
        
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
    
    global step_num goal_diff xg yg
    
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
    
    t = [0,cumsum(sqrt(diff(x_ctl).^2 + diff(y_ctl).^2))];
    x_seq = pchip(t,x_ctl);
    y_seq = pchip(t,y_ctl);
    tp = linspace(t(id_init),t(id_init+1),step_num);
    S_x = ppval(x_seq,tp);
    S_y = ppval(y_seq,tp);
    
    S_x = S_x(2:end);
    S_y = S_y(2:end);
    
    % check if curve includes goal area
    for i=2:1:length(S_x)
        dist = sqrt((S_x(i)-xg)^2+(S_y(i)-yg)^2);
        if dist < goal_diff
            S_x = S_x(2:i);
            S_y = S_y(2:i);
            return
        end
    end
end

function [state_opt cost_opt] = opt_vel(S_x, S_y, v_cur, x_cur, y_cur)
    
    dist = sqrt((S_x(1)-x_cur)^2+(S_y(1)-y_cur)^2);
    for i=1:1:length(S_x)-1    
        delta_d = sqrt((S_x(i+1)-S_x(i))^2+(S_y(i+1)-S_y(i))^2);
        dist = dist + delta_d;
    end
    last_xy_id = size(S_x,2);
    v_tmp = 1.0;
    cost_tmp = 1*dist;
    
    state_tmp = [[S_x(last_xy_id) S_y(last_xy_id)] v_tmp -1 -1]';
     
    cost_opt = cost_tmp;
    state_opt = state_tmp;
    
end

function cost = calc_cost(t_roll, t_pitch, t_yaw, t_x, t_y, t_z)
    
    global edge roll_th pitch_th yaw_th

    cost = 0.0;
    dist = 0.0;
    yaw = t_yaw(2) - t_yaw(1);
    
    for i=1:1:length(t_roll)
        cost = cost + t_roll(i)/roll_th + t_pitch(i)/pitch_th;
        if(i>1)
            dist = dist + sqrt((t_x(i) - t_x(i-1))^2+...
                               (t_y(i) - t_y(i-1))^2+...
                               (t_z(i) - t_z(i-1))^2);
            yaw = yaw + t_yaw(i) - t_yaw(i-1);
        end
    end
    cost = cost/length(t_roll); % average
    cost = cost + dist/edge + abs(yaw)/yaw_th;
end
% EOF ------------------------------------------------------------

