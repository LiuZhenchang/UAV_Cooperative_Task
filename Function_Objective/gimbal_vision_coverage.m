%*******************************************************************************************
% Function: gimbal_vision_coverage
% Description: Real-time calculation of grids covered by UAV field of view (elliptical model).
%              This function computes which map grids are covered by the UAV's gimbal vision
%              based on an elliptical projection model, considering the UAV's position,
%              orientation, and gimbal angles.
% Input:      uav_predict - UAV structure containing predicted states (x, y, map parameters, etc.)
% Output:     covered_grids - Matrix of covered grid indices [column, row] (Nx2)
% Output:     coverage_mask - Boolean matrix (size of map grids) indicating coverage status
%*******************************************************************************************

function [covered_grids,coverage_mask] = gimbal_vision_coverage(uav_predict)
    
    % Calculate ellipse parameters
    [ai, bi, shifta, shiftb, A, B, C] = ellipse_cal(uav_predict);
    
    % Ellipse center world coordinates
    ellipse_cx = uav_predict.x + shifta;
    ellipse_cy = uav_predict.y + shiftb;
    
    % Calculate rotation angle
    theta = 0.5 * atan2(B, A - C);
    
    % Precompute rotation matrix
    cos_theta = cos(theta);
    sin_theta = sin(theta);
    
    % Determine grid range to check (performance optimization)
    [min_row, max_row, min_col, max_col] = get_search_range(...
        ellipse_cx, ellipse_cy, ai, bi, uav_predict);
    
    % Initialize results
    covered_grids = [];
    coverage_mask = false(uav_predict.map_x_max / uav_predict.map_grid_size, uav_predict.map_y_max / uav_predict.map_grid_size);
    
    % Traverse potentially covered grids
    for row = min_row:max_row
        for col = min_col:max_col
            % Check if grid is within map boundaries
            if row < 1 || row > uav_predict.map_y_max/uav_predict.map_grid_size || col < 1 || col > uav_predict.map_x_max/uav_predict.map_grid_size
                continue;
            end
            
            % Calculate world coordinates of grid center
            grid_x = uav_predict.map_x_min + (col - 0.5) * uav_predict.map_grid_size;
            grid_y = uav_predict.map_y_min + (row - 0.5) * uav_predict.map_grid_size;
            
            % Calculate coordinates relative to ellipse center
            dx = grid_x - ellipse_cx;
            dy = grid_y - ellipse_cy;
            
            % Rotate to ellipse coordinate system
            dx_rot = dx * cos_theta + dy * sin_theta;
            dy_rot = -dx * sin_theta + dy * cos_theta;
            
            % Check if inside ellipse
            if (dx_rot^2 / ai^2 + dy_rot^2 / bi^2) <= 1
                covered_grids = [covered_grids; col, row];
                coverage_mask(col, row) = true;
            end
        end
    end
end

function [min_row, max_row, min_col, max_col] = get_search_range(...
    ellipse_cx, ellipse_cy, ai, bi, uav_predict)
    % Determine grid search range (performance optimization)
    
    % Calculate ellipse bounding box
    margin = 1.2; % Safety margin coefficient
    x_min = ellipse_cx - ai * margin;
    x_max = ellipse_cx + ai * margin;
    y_min = ellipse_cy - bi * margin;
    y_max = ellipse_cy + bi * margin;
    
    % Convert to grid indices
    min_col = max(1, floor((x_min - uav_predict.map_x_min) / uav_predict.map_grid_size)+1);
    max_col = min(uav_predict.map_x_max / uav_predict.map_grid_size, ceil((x_max - uav_predict.map_x_min) / uav_predict.map_grid_size));
    min_row = max(1, floor((y_min - uav_predict.map_y_min) / uav_predict.map_grid_size) + 1);
    max_row = min(uav_predict.map_y_max / uav_predict.map_grid_size, ceil((y_max - uav_predict.map_y_min) / uav_predict.map_grid_size));
end