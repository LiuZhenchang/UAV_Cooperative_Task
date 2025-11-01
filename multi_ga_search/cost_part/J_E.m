%**********************************************************************************************************************************
% Discription:search cost def(obs avoidance)
% Author: laotoudadianhua22
%**********************************************************************************************************************************
function JE = J_E(state_history, state_series, map)
    

    %—— xy coordinate——%
    x_s = state_series(1, :);
    y_s = state_series(2, :);
    x_h = state_history(1, :);
    y_h = state_history(2, :);

    %paradef
    thresh = 0.5;     
    stationary_penalty_weight = 10; 

    %—— map traj to xg/yg ——% 
    col_s = floor(x_s / map.grid_size) + 1;
    row_s = floor(y_s / map.grid_size) + 1;
    % boundary
    row_s = min(max(row_s, 1), size(map.prob,1));
    col_s = min(max(col_s, 1), size(map.prob,2));

    % prob cal
    p_s = arrayfun(@(r,c) map.prob(r,c), row_s, col_s);

    DX_h = bsxfun(@minus, x_s, x_h.');
    DY_h = bsxfun(@minus, y_s, y_h.');
    D_h  = sqrt(DX_h.^2 + DY_h.^2);
    dmin = min(D_h, [], 1);
    mask = (dmin > thresh);   

    %—— punish for not moving ——%
    DX_move = diff(x_s);
    DY_move = diff(y_s);
    D_move  = sqrt(DX_move.^2 + DY_move.^2);
    stationary_penalty = sum(D_move < 0.2);

    %—— total reward ——%
    JE = sum(p_s(mask)) ...
         - stationary_penalty_weight * stationary_penalty;
end
