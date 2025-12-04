classdef FixedWingRelayDesign < handle
    % 固定翼通信中继轨迹设计类
    % 使用拉梅曲线（Lemniscate）作为巡航轨迹，并显示通信覆盖区域
    
    properties
        area_length        % 任务区域长度 (m)
        area_width         % 任务区域宽度 (m)
        max_comm_delay     % 最大允许通信延迟 (s)
        num_fixed_wing     % 固定翼数量
        comm_range         % 通信半径 (m)
        cruise_speed       % 巡航速度 (m/s)
        max_yaw_rate       % 最大偏航角速率 (rad/s)
        turn_radius        % 最小转弯半径 (m)
        overlap_ratio      % 区域重叠比例
    end
    
    methods
        function obj = FixedWingRelayDesign(area_length, area_width, max_delay, ...
                                           num_drones, comm_range, cruise_speed, max_yaw_rate)
            % 构造函数
            obj.area_length = area_length;
            obj.area_width = area_width;
            obj.max_comm_delay = max_delay;
            obj.num_fixed_wing = num_drones;
            obj.comm_range = comm_range;
            obj.cruise_speed = cruise_speed;
            obj.max_yaw_rate = max_yaw_rate;
            
            % 计算最小转弯半径
            obj.turn_radius = cruise_speed / max_yaw_rate;
            obj.overlap_ratio = 0.2;
        end
        
        function [sub_areas, assignment] = designRelayAreas(obj)
            % 设计通信中继区域划分
            
            % 计算单架固定翼的有效覆盖长度
            scan_efficiency = 0.6;
            effective_cover_length = obj.cruise_speed * obj.max_comm_delay * scan_efficiency;
            
            % 计算条带宽度（考虑通信半径和重叠）
            strip_width = 2 * obj.comm_range * (1 - obj.overlap_ratio);
            
            % 计算所需条带数
            required_strips = ceil(obj.area_width / strip_width);
            
            % 调整条带宽度以适应可用无人机数量
            if obj.num_fixed_wing < required_strips
                strip_width = obj.area_width / obj.num_fixed_wing;
                actual_strips = obj.num_fixed_wing;
                fprintf('警告: 固定翼数量不足，调整条带宽度为%.1f米\n', strip_width);
            else
                actual_strips = min(obj.num_fixed_wing, ceil(obj.area_width / strip_width));
            end
            
            % 划分区域
            sub_areas = {};
            strip_width_actual = obj.area_width / actual_strips;
            
            for i = 1:actual_strips
                y_min = (i-1) * strip_width_actual;
                y_max = i * strip_width_actual;
                
                % 将每个条带分为多个扫描段
                num_segments = ceil(obj.area_length / effective_cover_length);
                
                for j = 1:num_segments
                    x_min = (j-1) * effective_cover_length;
                    x_max = min(j * effective_cover_length, obj.area_length);
                    
                    sub_areas{end+1} = [x_min, y_min, x_max, y_max];
                end
            end
            
            % 分配扫描段给固定翼
            assignment = obj.assignSegmentsToDrones(sub_areas);
        end
        
        function assignment = assignSegmentsToDrones(obj, sub_areas)
            % 将扫描段分配给各固定翼
            
            num_segments = length(sub_areas);
            segments_per_drone = ceil(num_segments / obj.num_fixed_wing);
            
            assignment = cell(obj.num_fixed_wing, 1);
            
            for i = 1:obj.num_fixed_wing
                start_idx = (i-1) * segments_per_drone + 1;
                end_idx = min(i * segments_per_drone, num_segments);
                
                if start_idx <= num_segments
                    assignment{i} = start_idx:end_idx;
                else
                    assignment{i} = [];
                end
            end
        end
        
        function [waypoints, flight_time] = generateLemniscatePath(obj, area_boundary, varargin)
            % 生成拉梅曲线（双纽线）轨迹
            % 拉梅曲线参数方程: 
            % x = a * cos(t) / (1 + sin(t)^2)
            % y = a * cos(t) * sin(t) / (1 + sin(t)^2)
            % 或者使用伯努利双纽线: (x^2 + y^2)^2 = a^2 * (x^2 - y^2)
            
            p = inputParser;
            addParameter(p, 'a', 0, @isnumeric); % 拉梅曲线参数a
            addParameter(p, 'num_points', 200, @isnumeric); % 轨迹点数
            addParameter(p, 'orientation', 'horizontal', @ischar); % 曲线方向
            parse(p, varargin{:});
            
            x_min = area_boundary(1); y_min = area_boundary(2);
            x_max = area_boundary(3); y_max = area_boundary(4);
            
            center_x = (x_min + x_max) / 2;
            center_y = (y_min + y_max) / 2;
            
            % 确定拉梅曲线的大小参数a
            if p.Results.a == 0
                % 自动计算a，使曲线适应区域
                a_x = (x_max - x_min) * 0.4; % 使用区域的40%作为曲线大小
                a_y = (y_max - y_min) * 0.4;
                a = min(a_x, a_y);
            else
                a = p.Results.a;
            end
            
            num_points = p.Results.num_points;
            orientation = p.Results.orientation;
            
            % 生成参数t
            t = linspace(0, 2*pi, num_points);
            
            % 生成拉梅曲线（伯努利双纽线）
            if strcmp(orientation, 'horizontal')
                % 水平方向的8字形
                denominator = 1 + sin(t).^2;
                x = a * cos(t) ./ denominator;
                y = a * cos(t) .* sin(t) ./ denominator;
            else
                % 垂直方向的8字形（旋转90度）
                denominator = 1 + sin(t).^2;
                x = a * cos(t) .* sin(t) ./ denominator;
                y = a * cos(t) ./ denominator;
            end
            
            % 平移到区域中心
            x = x + center_x;
            y = y + center_y;
            
            waypoints = [x', y'];
            
            % 计算轨迹长度和飞行时间
            trajectory_length = obj.calculateTrajectoryLength(waypoints);
            flight_time = trajectory_length / obj.cruise_speed;
            
            fprintf('拉梅曲线轨迹生成完成: %d个航点, 轨迹长度: %.1f米, 预计飞行时间: %.1f秒\n', ...
                    num_points, trajectory_length, flight_time);
        end
        
        function length = calculateTrajectoryLength(obj, waypoints)
            % 计算轨迹总长度
            length = 0;
            for i = 1:size(waypoints, 1)-1
                segment_length = norm(waypoints(i+1, :) - waypoints(i, :));
                length = length + segment_length;
            end
            % 加上从终点到起点的距离（闭合曲线）
            segment_length = norm(waypoints(end, :) - waypoints(1, :));
            length = length + segment_length;
        end
        
        function [smoothed_waypoints, curvature] = smoothTrajectory(obj, waypoints, max_curvature)
            % 平滑轨迹以满足偏航角速率约束
            
            if nargin < 3
                max_curvature = 1 / obj.turn_radius; % 最大曲率
            end
            
            smoothed_waypoints = waypoints;
            curvature = zeros(size(waypoints, 1), 1);
            
            % 简单的滑动平均平滑
            window_size = 5;
            for i = 1:size(waypoints, 1)
                start_idx = max(1, i - floor(window_size/2));
                end_idx = min(size(waypoints, 1), i + floor(window_size/2));
                
                window_points = waypoints(start_idx:end_idx, :);
                smoothed_waypoints(i, :) = mean(window_points, 1);
                
                % 计算曲率
                if i > 1 && i < size(waypoints, 1)
                    v1 = waypoints(i, :) - waypoints(i-1, :);
                    v2 = waypoints(i+1, :) - waypoints(i, :);
                    
                    if norm(v1) > 0 && norm(v2) > 0
                        v1 = v1 / norm(v1);
                        v2 = v2 / norm(v2);
                        curvature(i) = acos(dot(v1, v2)) / (norm(waypoints(i, :) - waypoints(i-1, :)) / 2 + ...
                                                           norm(waypoints(i+1, :) - waypoints(i, :)) / 2);
                    end
                end
            end
            
            % 检查曲率是否满足约束
            max_detected_curvature = max(curvature);
            if max_detected_curvature > max_curvature
                fprintf('警告: 轨迹最大曲率 %.6f 超过限制 %.6f，可能需要进一步平滑\n', ...
                        max_detected_curvature, max_curvature);
            end
        end
        
        function metrics = calculatePerformance(obj, sub_areas)
            % 计算性能指标
            
            total_area = 0;
            max_scan_time = 0;
            
            for i = 1:length(sub_areas)
                area = sub_areas{i};
                x_min = area(1); y_min = area(2);
                x_max = area(3); y_max = area(4);
                
                area_size = (x_max - x_min) * (y_max - y_min);
                total_area = total_area + area_size;
                
                % 估算拉梅曲线的扫描时间
                % 假设拉梅曲线长度约为区域周长的0.6倍
                perimeter = 2 * ((x_max - x_min) + (y_max - y_min));
                lemniscate_length = perimeter * 0.6;
                scan_time = lemniscate_length / obj.cruise_speed;
                max_scan_time = max(max_scan_time, scan_time);
            end
            
            % 检查是否满足延迟要求
            meets_delay_requirement = max_scan_time <= obj.max_comm_delay;
            
            metrics = struct();
            metrics.total_coverage_area = total_area;
            metrics.max_scan_time = max_scan_time;
            metrics.meets_delay_requirement = meets_delay_requirement;
            metrics.num_sub_areas = length(sub_areas);
            metrics.turn_radius = obj.turn_radius;
            metrics.coverage_efficiency = total_area / (length(sub_areas) * pi * obj.comm_range^2);
        end
        
        function plotResults(obj, sub_areas, waypoints_cell)
            % 可视化结果，包括轨迹和通信覆盖区域
            
            figure('Position', [100, 100, 1400, 1000]);
            
            % 绘制区域划分
            subplot(2,3,1);
            hold on; grid on; axis equal;
            title('区域划分结果');
            xlabel('X坐标 (m)'); ylabel('Y坐标 (m)');
            
            colors = lines(length(sub_areas));
            for i = 1:length(sub_areas)
                area = sub_areas{i};
                rectangle('Position', [area(1), area(2), area(3)-area(1), area(4)-area(2)], ...
                         'EdgeColor', colors(i,:), 'LineWidth', 2, 'FaceColor', [colors(i,:), 0.1]);
                text(mean(area([1,3])), mean(area([2,4])), sprintf('%d', i), ...
                    'HorizontalAlignment', 'center', 'FontWeight', 'bold');
            end
            xlim([0, obj.area_length]); ylim([0, obj.area_width]);
            
            % 绘制通信范围
            subplot(2,3,2);
            hold on; grid on; axis equal;
            title('通信范围覆盖');
            xlabel('X坐标 (m)'); ylabel('Y坐标 (m)');
            
            for i = 1:length(sub_areas)
                area = sub_areas{i};
                center_x = mean(area([1,3]));
                center_y = mean(area([2,4]));
                
                % 绘制通信范围圆
                theta = linspace(0, 2*pi, 100);
                x_circle = center_x + obj.comm_range * cos(theta);
                y_circle = center_y + obj.comm_range * sin(theta);
                plot(x_circle, y_circle, '--', 'Color', [0.5, 0.5, 0.5], 'LineWidth', 1);
                
                rectangle('Position', [area(1), area(2), area(3)-area(1), area(4)-area(2)], ...
                         'EdgeColor', 'b', 'LineWidth', 1, 'FaceColor', [0, 0, 1, 0.05]);
            end
            xlim([0, obj.area_length]); ylim([0, obj.area_width]);
            
            % 绘制拉梅曲线轨迹
            if nargin > 2 && ~isempty(waypoints_cell)
                % 子图3：仅显示轨迹
                subplot(2,3,3);
                hold on; grid on; axis equal;
                title('固定翼拉梅曲线轨迹');
                xlabel('X坐标 (m)'); ylabel('Y坐标 (m)');
                
                % 预定义颜色
                plot_colors = lines(length(waypoints_cell));
                
                for i = 1:min(3, length(waypoints_cell)) % 最多显示3条路径
                    waypoints = waypoints_cell{i};
                    plot(waypoints(:,1), waypoints(:,2), 'LineWidth', 2, 'Color', plot_colors(i,:));
                    plot(waypoints(1,1), waypoints(1,2), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
                    plot(waypoints(end,1), waypoints(end,2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
                    
                    % 标注轨迹信息
                    if i == 1
                        idx = round(size(waypoints,1)/2);
                        text(waypoints(idx,1), waypoints(idx,2), ...
                            '拉梅曲线', 'BackgroundColor', 'white');
                    end
                end
                xlim([0, obj.area_length]); ylim([0, obj.area_width]);
                legend('飞行路径', '起点', '终点', 'Location', 'best');
                
                % 子图4：显示轨迹和通信覆盖区域
                subplot(2,3,4);
                hold on; grid on; axis equal;
                title('轨迹与通信覆盖区域（关键点）');
                xlabel('X坐标 (m)'); ylabel('Y坐标 (m)');
                
                % 预定义颜色
                plot_colors = lines(length(waypoints_cell));
                
                for i = 1:length(waypoints_cell) % 显示路径
                    waypoints = waypoints_cell{i};
                    
                    % 绘制轨迹
                    plot(waypoints(:,1), waypoints(:,2), 'LineWidth', 3, 'Color', plot_colors(i,:));
                    
                    % 在关键点绘制通信覆盖圆
                    step = max(1, floor(size(waypoints, 1) / 8)); % 选择8个关键点
                    for j = 1:step:size(waypoints, 1)
                        % 绘制通信覆盖圆
                        theta = linspace(0, 2*pi, 50);
                        x_circle = waypoints(j,1) + obj.comm_range * cos(theta);
                        y_circle = waypoints(j,2) + obj.comm_range * sin(theta);
                        
                        % 使用半透明填充
                        fill(x_circle, y_circle, plot_colors(i,:), 'FaceAlpha', 0.2, 'EdgeAlpha', 0.3);
                        
                        % 标记无人机位置
                        plot(waypoints(j,1), waypoints(j,2), 'o', 'MarkerSize', 6, ...
                            'MarkerFaceColor', plot_colors(i,:), 'MarkerEdgeColor', 'k');
                    end
                    
                    % 标记起点和终点
                    plot(waypoints(1,1), waypoints(1,2), 'go', 'MarkerSize', 10, ...
                         'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
                    plot(waypoints(end,1), waypoints(end,2), 'ro', 'MarkerSize', 10, ...
                         'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
                end
                xlim([0, obj.area_length]); ylim([0, obj.area_width]);
                
                % 子图5：显示轨迹和连续通信覆盖
                subplot(2,3,5);
                hold on; grid on; axis equal;
                title('轨迹与连续通信覆盖');
                xlabel('X坐标 (m)'); ylabel('Y坐标 (m)');
                
                % 选择一个轨迹进行详细显示
                if ~isempty(waypoints_cell)
                    waypoints = waypoints_cell{1};
                    
                    % 绘制轨迹
                    plot(waypoints(:,1), waypoints(:,2), 'LineWidth', 3, 'Color', 'b');
                    
                    % 绘制连续通信覆盖区域（轨迹的缓冲区）
                    [x_buffer, y_buffer] = obj.calculateTrajectoryBuffer(waypoints, obj.comm_range);
                    fill(x_buffer, y_buffer, 'b', 'FaceAlpha', 0.2, 'EdgeAlpha', 0.5);
                    
                    % 标记起点和终点
                    plot(waypoints(1,1), waypoints(1,2), 'go', 'MarkerSize', 10, ...
                         'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
                    plot(waypoints(end,1), waypoints(end,2), 'ro', 'MarkerSize', 10, ...
                         'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'LineWidth', 2);
                    
                    % 添加图例
                    legend('飞行轨迹', '通信覆盖区域', '起点', '终点', 'Location', 'best');
                end
                xlim([0, obj.area_length]); ylim([0, obj.area_width]);
            end
            
            % 绘制性能指标
            subplot(2,3,6);
            metrics = obj.calculatePerformance(sub_areas);
            
            if metrics.meets_delay_requirement
                status_text = '满足延迟要求';
                status_color = 'green';
            else
                status_text = '不满足延迟要求';
                status_color = 'red';
            end
            
            text(0.1, 0.9, sprintf('性能指标:'), 'FontSize', 12, 'FontWeight', 'bold');
            text(0.1, 0.8, sprintf('总覆盖面积: %.0f m²', metrics.total_coverage_area), 'FontSize', 10);
            text(0.1, 0.7, sprintf('最大扫描时间: %.1f s', metrics.max_scan_time), 'FontSize', 10);
            text(0.1, 0.6, sprintf('延迟要求: %.0f s', obj.max_comm_delay), 'FontSize', 10);
            text(0.1, 0.5, sprintf('状态: %s', status_text), 'FontSize', 10, 'Color', status_color);
            text(0.1, 0.4, sprintf('转弯半径: %.0f m', metrics.turn_radius), 'FontSize', 10);
            text(0.1, 0.3, sprintf('覆盖效率: %.2f', metrics.coverage_efficiency), 'FontSize', 10);
            text(0.1, 0.2, sprintf('通信半径: %.0f m', obj.comm_range), 'FontSize', 10);
            text(0.1, 0.1, sprintf('轨迹类型: 拉梅曲线'), 'FontSize', 10, 'Color', 'blue', 'FontWeight', 'bold');
            
            axis off;
            
            sgtitle('固定翼通信中继轨迹设计与通信覆盖分析');
        end
        
        function [x_buffer, y_buffer] = calculateTrajectoryBuffer(obj, waypoints, buffer_distance)
            % 计算轨迹的缓冲区（通信覆盖区域）
            
            % 简化方法：对轨迹进行样条插值，然后计算偏移
            % 这里使用简单的凸包方法近似
            
            % 创建轨迹点的凸包
            if size(waypoints, 1) > 2
                k = convhull(waypoints(:,1), waypoints(:,2));
                hull_points = waypoints(k, :);
            else
                hull_points = waypoints;
            end
            
            % 对凸包进行缓冲
            theta = 0:pi/20:2*pi;
            x_buffer = [];
            y_buffer = [];
            
            for i = 1:size(hull_points, 1)
                x_circle = hull_points(i,1) + buffer_distance * cos(theta);
                y_circle = hull_points(i,2) + buffer_distance * sin(theta);
                
                if isempty(x_buffer)
                    x_buffer = x_circle;
                    y_buffer = y_circle;
                else
                    % 合并点集
                    x_buffer = [x_buffer, x_circle];
                    y_buffer = [y_buffer, y_circle];
                end
            end
            
            % 计算合并点集的凸包作为最终缓冲区
            k = convhull(x_buffer, y_buffer);
            x_buffer = x_buffer(k);
            y_buffer = y_buffer(k);
        end
        
        function plotCoverageAnalysis(obj, waypoints_cell)
            % 专门分析通信覆盖效果的图表
            
            if isempty(waypoints_cell)
                return;
            end
            
            figure('Position', [200, 200, 1200, 800]);
            
            % 选择第一个轨迹进行详细分析
            waypoints = waypoints_cell{1};
            
            % 计算覆盖度分析
            coverage_map = zeros(ceil(obj.area_length/50), ceil(obj.area_width/50)); % 50m分辨率
            
            % 模拟飞行过程中的覆盖
            time_step = 1; % 1秒
            total_time = obj.calculateTrajectoryLength(waypoints) / obj.cruise_speed;
            
            for t = 0:time_step:total_time
                % 估算当前位置
                dist_covered = t * obj.cruise_speed;
                current_pos = obj.estimatePositionAtDistance(waypoints, dist_covered);
                
                if ~isempty(current_pos)
                    % 标记覆盖区域
                    [x_grid, y_grid] = meshgrid(1:size(coverage_map,2), 1:size(coverage_map,1));
                    x_real = (x_grid - 1) * 50 + 25;
                    y_real = (y_grid - 1) * 50 + 25;
                    
                    distances = sqrt((x_real - current_pos(1)).^2 + (y_real - current_pos(2)).^2);
                    covered_cells = distances <= obj.comm_range;
                    coverage_map(covered_cells) = coverage_map(covered_cells) + 1;
                end
            end
            
            % 绘制覆盖热图
            subplot(2,2,1);
            imagesc(coverage_map');
            axis equal tight;
            colorbar;
            title('通信覆盖热图');
            xlabel('X方向网格');
            ylabel('Y方向网格');
            
            % 绘制轨迹和覆盖区域
            subplot(2,2,2);
            hold on; grid on; axis equal;
            
            % 绘制轨迹
            plot(waypoints(:,1), waypoints(:,2), 'b-', 'LineWidth', 2);
            
            % 绘制覆盖区域示例
            step = max(1, floor(size(waypoints, 1) / 6));
            colors = jet(6);
            for i = 1:step:size(waypoints,1)
                idx = ceil(i/step);
                if idx > 6, idx = 6; end
                
                theta = linspace(0, 2*pi, 50);
                x_circle = waypoints(i,1) + obj.comm_range * cos(theta);
                y_circle = waypoints(i,2) + obj.comm_range * sin(theta);
                
                fill(x_circle, y_circle, colors(idx,:), 'FaceAlpha', 0.3, ...
                     'EdgeColor', colors(idx,:), 'EdgeAlpha', 0.5);
                
                % 标记无人机位置
                plot(waypoints(i,1), waypoints(i,2), 'o', 'Color', colors(idx,:), ...
                     'MarkerFaceColor', colors(idx,:), 'MarkerSize', 6);
            end
            
            plot(waypoints(1,1), waypoints(1,2), 'go', 'MarkerSize', 10, ...
                 'MarkerFaceColor', 'g', 'LineWidth', 2);
            plot(waypoints(end,1), waypoints(end,2), 'ro', 'MarkerSize', 10, ...
                 'MarkerFaceColor', 'r', 'LineWidth', 2);
            
            title('轨迹与分时段通信覆盖');
            xlabel('X坐标 (m)'); ylabel('Y坐标 (m)');
            xlim([0, obj.area_length]); ylim([0, obj.area_width]);
            
            % 绘制覆盖统计
            subplot(2,2,3);
            max_coverage = max(coverage_map(:));
            histogram(coverage_map(coverage_map > 0), 20);
            xlabel('覆盖次数');
            ylabel('网格单元数量');
            title('覆盖次数分布');
            grid on;
            
            % 覆盖统计信息
            subplot(2,2,4);
            total_cells = numel(coverage_map);
            covered_cells = sum(coverage_map(:) > 0);
            avg_coverage = mean(coverage_map(coverage_map > 0));
            max_coverage_time = max(coverage_map(:)) * time_step;
            
            text(0.1, 0.9, '覆盖统计信息:', 'FontSize', 12, 'FontWeight', 'bold');
            text(0.1, 0.8, sprintf('总网格单元: %d', total_cells), 'FontSize', 10);
            text(0.1, 0.7, sprintf('被覆盖单元: %d (%.1f%%)', covered_cells, covered_cells/total_cells*100), 'FontSize', 10);
            text(0.1, 0.6, sprintf('平均覆盖次数: %.1f', avg_coverage), 'FontSize', 10);
            text(0.1, 0.5, sprintf('最大覆盖时间: %.1f秒', max_coverage_time), 'FontSize', 10);
            text(0.1, 0.4, sprintf('通信半径: %.0f米', obj.comm_range), 'FontSize', 10);
            
            axis off;
            
            sgtitle('通信覆盖效果详细分析');
        end
        
        function pos = estimatePositionAtDistance(obj, waypoints, distance)
            % 估算在轨迹上飞行指定距离后的位置
            
            if distance <= 0
                pos = waypoints(1, :);
                return;
            end
            
            cumulative_dist = 0;
            for i = 1:size(waypoints,1)-1
                segment_length = norm(waypoints(i+1,:) - waypoints(i,:));
                if cumulative_dist + segment_length >= distance
                    % 在这个线段上
                    ratio = (distance - cumulative_dist) / segment_length;
                    pos = waypoints(i,:) + ratio * (waypoints(i+1,:) - waypoints(i,:));
                    return;
                end
                cumulative_dist = cumulative_dist + segment_length;
            end
            
            % 如果距离超过轨迹长度，返回终点
            pos = waypoints(end, :);
        end
    end
end

