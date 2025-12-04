%*******************************************************************************************
% Description:  Calculate the grid information covered by the UAV's conical field of view,
% which is a conical area in front of the drone with specified angle and range.
% 
% Inputs:
%   uav                 - UAV structure containing:
%       .xg, .yg        - UAV position in grid coordinates
%       .yaw            - UAV yaw angle (radians), 0 = facing east (positive x)
%       .map_grid_size   - Grid size in meters
%       .proba          - Probability map (for getting map dimensions)
%   fov_angle           - Field of view angle in degrees (default: 60°)
%   max_range          - Maximum detection range in meters (default: 50m)
% 
% Outputs:
%   cover_grid          - Grids covered by conical FOV [x, y coordinates]
%   cover_num           - Number of grids covered by FOV
%*******************************************************************************************

function [cover_grid, cover_num] = Conical_Seeker(uav)
    % Set default parameters if not provided
    % if nargin < 2  %输入参数个数
        fov_angle = 120;  % Default 60 degree field of view
    % end
    % if nargin < 3
        max_range = 150;  % Default 150 meter detection range
    % end
    
    % Convert parameters to grid units
    search_range_grid = floor(max_range / uav.map_grid_size);
    
    % Convert FOV angle to radians and get half-angle
    fov_angle_rad = deg2rad(fov_angle);  
    half_fov = fov_angle_rad / 2;
    
    % Get map dimensions
    map_grid = size(uav.proba);
    uav_grid = [uav.xg, uav.yg];
    
    % Calculate bounding box for efficient search (reduced search area)
    bbox_margin = ceil(search_range_grid * 1.2);  % 20% margin for safety
    
    % Calculate search boundaries
    cover_x_min = max(1, uav_grid(1) - bbox_margin);
    cover_x_max = min(map_grid(1), uav_grid(1) + bbox_margin);
    cover_y_min = max(1, uav_grid(2) - bbox_margin);
    cover_y_max = min(map_grid(2), uav_grid(2) + bbox_margin);
    
    % Initialize counters
    index = 1;
    cover_grid = zeros((cover_x_max-cover_x_min+1) * (cover_y_max-cover_y_min+1), 2);
    
    % Pre-calculate trigonometric values for efficiency
    cos_yaw = cos(uav.yaw);
    sin_yaw = sin(uav.yaw);
    cos_half_fov = cos(half_fov);
    
    % Iterate through potential grids in bounding box
    for i = cover_x_min:cover_x_max
        for j = cover_y_min:cover_y_max
            % Calculate vector from UAV to grid point
            dx = i - uav_grid(1);
            dy = j - uav_grid(2);
            
            % Check if grid is within maximum range
            distance = sqrt(dx^2 + dy^2);
            if distance > search_range_grid || distance == 0
                continue;  % Skip if beyond range or at UAV position
            end
            
            % Normalize the vector for angle calculation
            if distance > 0
                dx_norm = dx / distance;
                dy_norm = dy / distance;
            else
                continue;
            end
            
            % Calculate dot product with UAV forward direction
            dot_product = dx_norm * cos_yaw + dy_norm * sin_yaw;
            
            % Check if grid is within FOV cone (using cosine for efficiency)
            if dot_product >= cos_half_fov
                % Grid is within conical FOV
                cover_grid(index, 1) = i;
                cover_grid(index, 2) = j;
                index = index + 1;
            end
        end
    end
    
    % Trim the output array to actual size
    cover_num = index - 1;
    if cover_num > 0
        cover_grid = cover_grid(1:cover_num, :);
    else
        cover_grid = [];
    end
end