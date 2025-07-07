function [cover_grid, cover_num] = Seeker_Center_Ellipse(uav)
    % para def
    map_x_max_grid = size(uav.proba, 1); 
    map_y_max_grid = size(uav.proba, 2); 
    grid_size = uav.map_grid_size;      
    map_x_min_world = uav.map_x_min;    
    map_y_min_world = uav.map_y_min;    

    % ellipse para def
    [ai, bi, shifta_param, shiftb_param, A_coeff, B_coeff, C_coeff] = ellipse_cal(uav);

    
    local_center_x = shifta_param;
    local_center_y = shiftb_param;
    total_yaw = uav.yaw + uav.psi_g; 
    
    cos_total_yaw = cos(total_yaw); 
    sin_total_yaw = sin(total_yaw);

    ellipse_center_x_world = uav.x + (local_center_x * cos_total_yaw - local_center_y * sin_total_yaw);
    ellipse_center_y_world = uav.y + (local_center_x * sin_total_yaw + local_center_y * cos_total_yaw);

    % determin which grid need to be check
    max_radius_approx = max(ai, bi); 

    min_bb_x_world = ellipse_center_x_world - max_radius_approx;
    max_bb_x_world = ellipse_center_x_world + max_radius_approx;
    min_bb_y_world = ellipse_center_y_world - max_radius_approx;
    max_bb_y_world = ellipse_center_y_world + max_radius_approx;

    
    start_gx = max(1, floor((min_bb_x_world - map_x_min_world) / grid_size) + 1);
    end_gx   = min(map_x_max_grid, ceil((max_bb_x_world - map_x_min_world) / grid_size));
    start_gy = max(1, floor((min_bb_y_world - map_y_min_world) / grid_size) + 1);
    end_gy   = min(map_y_max_grid, ceil((max_bb_y_world - map_y_min_world) / grid_size));

    if start_gx > end_gx || start_gy > end_gy
        cover_grid = zeros(0, 2);
        cover_num = 0;
        return;
    end

   
    [GX_indices, GY_indices] = meshgrid(start_gx:end_gx, start_gy:end_gy);
    
   
    grid_center_offset_x = map_x_min_world - 0.5 * grid_size;
    grid_center_offset_y = map_y_min_world - 0.5 * grid_size;

    GRID_CENTER_X_WORLD = grid_center_offset_x + GX_indices * grid_size;
    GRID_CENTER_Y_WORLD = grid_center_offset_y + GY_indices * grid_size;
    
  
    X_REL_TO_CENTER = GRID_CENTER_X_WORLD - ellipse_center_x_world;
    Y_REL_TO_CENTER = GRID_CENTER_Y_WORLD - ellipse_center_y_world;
    
    % using ellipse equation to check which gird is in FOV
    % A*x'^2 + B*x'*y' + C*y'^2 <= 1
    is_inside_ellipse = (A_coeff * X_REL_TO_CENTER.^2 + ...
                         B_coeff * X_REL_TO_CENTER .* Y_REL_TO_CENTER + ...
                         C_coeff * Y_REL_TO_CENTER.^2 <= 1);
    
   
    covered_gx = GX_indices(is_inside_ellipse);
    covered_gy = GY_indices(is_inside_ellipse);
    if ~isempty(covered_gx)
        cover_grid = [covered_gx(:), covered_gy(:)]; 
        cover_num = length(covered_gx);
    else
        cover_grid = zeros(0, 2); 
        cover_num = 0;
    end
end