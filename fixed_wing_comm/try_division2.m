clc

% 运行示例
fprintf('正在运行拉梅曲线轨迹设计与通信覆盖分析示例...\n');
runLemniscateWithCoverageExample();

% 主函数
function runLemniscateWithCoverageExample()
    % 参数设置
    area_length = 5000;    % 5km 长度
    area_width = 3000;     % 3km 宽度
    max_delay = 60;       % 1分钟最大延迟
    num_drones = 12;        % 6架固定翼
    comm_range = 1000;     % 1km通信半径
    cruise_speed = 30;     % 30m/s巡航速度
    max_yaw_rate = deg2rad(15); % 最大偏航角速率 15°/s
    
    % 创建设计对象
    designer = FixedWingRelayDesign(area_length, area_width, max_delay, ...
                                   num_drones, comm_range, cruise_speed, max_yaw_rate);
    
    fprintf('=== 固定翼通信中继轨迹设计（拉梅曲线+通信覆盖分析）===\n');
    fprintf('任务区域: %.0f x %.0f m\n', area_length, area_width);
    fprintf('固定翼数量: %d架\n', num_drones);
    fprintf('通信半径: %.0f m\n', comm_range);
    fprintf('巡航速度: %.1f m/s\n', cruise_speed);
    fprintf('最大偏航角速率: %.1f °/s\n', rad2deg(max_yaw_rate));
    fprintf('计算得到最小转弯半径: %.0f m\n', designer.turn_radius);
    
    % 1. 区域划分
    [sub_areas, assignment] = designer.designRelayAreas();
    
    fprintf('\n=== 区域划分结果 ===\n');
    for i = 1:length(sub_areas)
        fprintf('子区域 %d: [%.0f, %.0f, %.0f, %.0f]\n', i, sub_areas{i});
    end
    
    % 2. 生成拉梅曲线轨迹
    waypoints_cell = {};
    fprintf('\n=== 拉梅曲线轨迹生成 ===\n');
    for i = 1:length(sub_areas) % 为区域生成轨迹
        [waypoints, flight_time] = designer.generateLemniscatePath(sub_areas{i}, ...
            'num_points', 200, 'orientation', 'horizontal');
        
        % 平滑轨迹以满足偏航角约束
        [smoothed_waypoints, curvature] = designer.smoothTrajectory(waypoints);
        
        waypoints_cell{end+1} = smoothed_waypoints;
        fprintf('区域 %d: %d个航点, 飞行时间 %.1f秒\n', i, size(smoothed_waypoints, 1), flight_time);
    end
    
    % 3. 性能评估
    metrics = designer.calculatePerformance(sub_areas);
    
    fprintf('\n=== 性能评估 ===\n');
    fprintf('总覆盖面积: %.0f m²\n', metrics.total_coverage_area);
    fprintf('最大扫描时间: %.1f 秒\n', metrics.max_scan_time);
    fprintf('是否满足延迟要求: %s\n', string(metrics.meets_delay_requirement));
    fprintf('子区域数量: %d\n', metrics.num_sub_areas);
    fprintf('覆盖效率: %.3f\n', metrics.coverage_efficiency);
    
    % 4. 可视化 - 主图
    designer.plotResults(sub_areas, waypoints_cell);
    
    % 5. 可视化 - 详细覆盖分析图
    designer.plotCoverageAnalysis(waypoints_cell);
    
    % 6. 部署建议
    fprintf('\n=== 部署建议 ===\n');
    if metrics.meets_delay_requirement
        fprintf('✓ 当前配置满足通信延迟要求\n');
    else
        fprintf('✗ 警告: 当前配置无法满足延迟要求，建议:\n');
        fprintf('  - 增加固定翼数量\n');
        fprintf('  - 提高巡航速度\n');
        fprintf('  - 使用更大的拉梅曲线参数\n');
    end
    
    fprintf('\n=== 通信覆盖分析 ===\n');
    fprintf('✓ 拉梅曲线中心区域覆盖时间更长\n');
    fprintf('✓ 8字形结构自然优化中心区域通信\n');
    fprintf('✓ 轨迹平滑有利于保持稳定通信链路\n');
end

