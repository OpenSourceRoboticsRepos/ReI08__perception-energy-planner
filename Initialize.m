
%Initialize 

%%
%=============================================================
% gen map data
%=============================================================
global map_x map_y xg yg 
%dgrid = 5;
xg = 230;
yg = 230;
map_x = 250;
map_y = 250;
%map = binaryOccupancyMap(xg, yg, dgrid);

image = imread('imageMap.png');
grayimage = rgb2gray(image);
bwimage = grayimage < 0.5;
map = binaryOccupancyMap(bwimage);

show(map);
%checkOccupancy(map,[15 10])


%%
%=============================================================
% Vehicle kinematics definition
%=============================================================
% rotor relative position from the centroid of the UAV
%  
%   (q4) O-----------O (q1)
%              | ^y
%             |V|  --> +x                                      
%              |
% 	(q2) O-----------O (q3)
%
% Definition of vehicle state
global x0 y0 v_max v_min v_step
x0 = 30;
y0 = 30;
p0 = [x0 y0]; % x, y
v0 = 0; % v
state_init = [p0 v0 0 -1 0 0 0]'; % [x, y], v, cost, parent_node_id, E, P, t
p0 = p0';

v_max = 10.0;
v_min = 1.0;
v_step = 0.5;


%%
%=============================================================
% Init and set param for RRT*
%=============================================================
%
global goal_diff edge step_num near_bias goal_bias mid_x mid_y d_g_0 

cost_inf = 12345678;
goal_diff = 10.0;
goal_id = -1;
cost_opt = cost_inf;

goal_bias = 9;
d_xg_x0 = xg-x0;
d_yg_y0 = yg-y0;
area_bias = 1.1;
d_g_0 = area_bias * sqrt(d_xg_x0^2+d_yg_y0^2)/2;
mid_x = (xg+x0)/2;
mid_y = (yg+y0)/2;

i_rrt = 5000;
edge = sqrt(d_xg_x0^2+d_yg_y0^2)/2*0.1;
near_bias = 100;
step_num = 3+1; % this is for spline interpolation parameter. 

xlim([0 map_x]);
ylim([0 map_y]);


tree = [state_init]';

global traj_opt_x traj_opt_y smooth_flag
smooth_flag = 1;


global tree_plot traj_plot
plot_step =  500;
plot_v_E_P = 1;
