%*******************************************************************************************
% Discription:  initialize target found probility & environment uncertainty
% input:        map                 map structure
% input:        TAR                 Targets structure array
% output:       map                 map structure
%*******************************************************************************************
function map=map_prob_init(map,TAR)
map.prob = zeros(map.y_max / map.grid_size, map.x_max / map.grid_size);
map.uncert = ones(size(map.prob));
c = 1.0;
alpha = 0.01;
v = 8.0;

[num_y_grids, num_x_grids] = size(map.prob);
[X_grid, Y_grid] = meshgrid(1:num_x_grids, 1:num_y_grids);
num_targets = length(TAR);
for t = 1:num_targets
    target_x = TAR(t).xg;
    target_y = TAR(t).yg;
    DX_t_matrix = X_grid - target_x;
    DY_t_matrix = Y_grid - target_y;
    Squared_Dist_matrix = DX_t_matrix.^2 + DY_t_matrix.^2;
    Prob_contribution = c * exp(-alpha * Squared_Dist_matrix / v);
    map.prob = map.prob + Prob_contribution;
end
% surf(X_grid,Y_grid,map.prob)
end

