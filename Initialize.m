
%Initialize 

%%
%=============================================================
% gen map data
%=============================================================
global map_x map_y xg yg dgrid % grid intervals
%dgrid = 5;
xg = 80;
yg = 80;
map_x = 120;
map_y = 120;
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
global x0 y0
x0 = 30;
y0 = 30;
p0 = [x0 y0]; % x, y
v0 = 0; % v
state_init = [p0 v0 0 -1]'; % [x, y], v, cost, parent_node_id
p0 = p0';


%%
%=============================================================
% Init and set param for RRT*
%=============================================================
%
global goal_diff edge step_num near_bias goal_bias mid_x mid_y d_g_0

cost_inf = 12345678;
goal_diff = 1.0;
goal_id = -1;
cost_opt = cost_inf;

goal_bias = 9;
d_xg_x0 = xg-x0;
d_yg_y0 = yg-y0;
area_bias = 1.1;
d_g_0 = area_bias * sqrt(d_xg_x0^2+d_yg_y0^2)/2;
mid_x = (xg+x0)/2;
mid_y = (yg+y0)/2;

i_rrt = 2000;
edge = sqrt(d_xg_x0^2+d_yg_y0^2)/2*0.1;
near_bias = 50;
step_num = 3+1; % this is for spline interpolation parameter. 

xlim([x0-5 xg+5]);
ylim([y0-5 yg+5]);


tree = [state_init]';

global tree_plot traj_plot
plot_step =  200;
