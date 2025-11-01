function [covered_grids,coverage_mask] = gimbal_vision_coverage(uav_predict)
    % 实时计算无人机视野覆盖的网格
    % 输入：
    %   uav: 无人机状态
    %   map_info: 地图信息结构体
    %     .grid_size: 网格大小(5米)
    %     .x_min, .x_max, .y_min, .y_max: 地图边界
    %     .grid_rows, .grid_cols: 网格行列数
    % 输出：
    %   covered_grids: 覆盖的网格索引 [row, col]
    %   coverage_mask: 布尔矩阵，表示每个网格是否被覆盖
    
    % 计算椭圆参数
    [ai, bi, shifta, shiftb, A, B, C] = ellipse_cal(uav_predict);
    
    % 椭圆中心世界坐标
    ellipse_cx = uav_predict.x + shifta;
    ellipse_cy = uav_predict.y + shiftb;
    
    % 计算旋转角度
    theta = 0.5 * atan2(B, A - C);
    
    % 预计算旋转矩阵
    cos_theta = cos(theta);
    sin_theta = sin(theta);
    
    % 确定需要检查的网格范围（优化性能）
    [min_row, max_row, min_col, max_col] = get_search_range(...
        ellipse_cx, ellipse_cy, ai, bi, uav_predict);
    
    % 初始化结果
    covered_grids = [];
    coverage_mask = false(uav_predict.map_x_max / uav_predict.map_grid_size, uav_predict.map_y_max / uav_predict.map_grid_size);
    
    % 遍历可能被覆盖的网格
    for row = min_row:max_row
        for col = min_col:max_col
            % 检查网格是否在地图范围内
            if row < 1 || row > uav_predict.map_y_max/uav_predict.map_grid_size || col < 1 || col > uav_predict.map_x_max/uav_predict.map_grid_size
                continue;
            end
            
            % 计算网格中心的世界坐标
            grid_x = uav_predict.map_x_min + (col - 0.5) * uav_predict.map_grid_size;
            grid_y = uav_predict.map_y_min + (row - 0.5) * uav_predict.map_grid_size;
            
            % 计算相对椭圆中心的坐标
            dx = grid_x - ellipse_cx;
            dy = grid_y - ellipse_cy;
            
            % 旋转到椭圆坐标系
            dx_rot = dx * cos_theta + dy * sin_theta;
            dy_rot = -dx * sin_theta + dy * cos_theta;
            
            % 检查是否在椭圆内
            if (dx_rot^2 / ai^2 + dy_rot^2 / bi^2) <= 1
                covered_grids = [covered_grids; col, row];
                coverage_mask(col, row) = true;
            end
        end
    end
end

function [min_row, max_row, min_col, max_col] = get_search_range(...
    ellipse_cx, ellipse_cy, ai, bi, uav_predict)
    % 确定需要搜索的网格范围（优化性能）
    
    % 计算椭圆边界框
    margin = 1.2; % 安全边界系数
    x_min = ellipse_cx - ai * margin;
    x_max = ellipse_cx + ai * margin;
    y_min = ellipse_cy - bi * margin;
    y_max = ellipse_cy + bi * margin;
    
    % 转换为网格索引
    min_col = max(1, floor((x_min - uav_predict.map_x_min) / uav_predict.map_grid_size)+1);
    max_col = min(uav_predict.map_x_max / uav_predict.map_grid_size, ceil((x_max - uav_predict.map_x_min) / uav_predict.map_grid_size));
    min_row = max(1, floor((y_min - uav_predict.map_y_min) / uav_predict.map_grid_size) + 1);
    max_row = min(uav_predict.map_y_max / uav_predict.map_grid_size, ceil((y_max - uav_predict.map_y_min) / uav_predict.map_grid_size));
end