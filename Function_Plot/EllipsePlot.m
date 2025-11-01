function h = EllipsePlot(UAV, i, step, colors)
    % 从UAV结构体中提取参数
    uav = UAV(i);
    A = uav.ellipse_history(step, 5);
    B = uav.ellipse_history(step, 6);
    C = uav.ellipse_history(step, 7);
    shifta = uav.ellipse_history(step, 3);
    shiftb = uav.ellipse_history(step, 4);
    uav_x = uav.state_history(step, 1);
    uav_y = uav.state_history(step, 2);
    center_x = uav_x + shifta;
    center_y = uav_y + shiftb;
    
    % 定义椭圆方程
    ellipse_eq_final = @(x, y) A * (x - center_x).^2 + B * (x - center_x) .* (y - center_y) + C * (y - center_y).^2 - 1;
    
    legend_text = sprintf('FOV of UAV %d', i);

    % 绘制椭圆
    axis equal;
    
    % --- 修改：在调用 fimplicit 时，添加 'DisplayName' 属性 ---
    h = fimplicit(ellipse_eq_final, [0 1600 0 800], ...
                  'LineWidth', 2, ...
                  'Color', colors(i,:), ...
                  'DisplayName', legend_text); % 将图例文字赋给DisplayName
                  
    xlim([0 1600]);
    ylim([0 800]);
end