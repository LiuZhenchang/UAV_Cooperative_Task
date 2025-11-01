% 无人机加速度计算示例
% 创建模拟数据（匀速圆周运动）
t = linspace(0, 10, 100)';  % 10秒，100个点
radius = 10;
omega = 1;  % 角速度 1 rad/s

% 圆周运动位置
x = radius * cos(omega * t);
y = radius * sin(omega * t);
z = 2 * t;  % 匀速上升

position = [x, y, z];

% 计算加速度
[acceleration, acc_magnitude,vel, vel_magnitude] = cal_Acceleration(position, t);

% 理论加速度值（用于验证）
% 圆周运动的向心加速度：a = ω²r
theoretical_acc_magnitude = omega^2 * radius * ones(size(t));
theoretical_vel_magnitude = omega * radius * ones(size(t));  %未考虑上升速度
% 可视化结果
figure;

% 位置图
subplot(5, 1, 1);
plot3(x, y, z, 'b', 'LineWidth', 1.5);
title('无人机轨迹');
xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
grid on;
axis equal;

% 加速度分量图
subplot(5, 1, 2);
plot(t, acceleration(:, 1), 'r', t, acceleration(:, 2), 'g', t, acceleration(:, 3), 'b', 'LineWidth', 1.5);
title('加速度分量');
xlabel('时间 (s)');
ylabel('加速度 (m/s²)');
legend('a_x', 'a_y', 'a_z');
grid on;

% 加速度大小比较
subplot(5, 1, 3);
plot(t, acc_magnitude, 'b', t, theoretical_acc_magnitude, 'r--', 'LineWidth', 1.5);
title('加速度大小');
xlabel('时间 (s)');
ylabel('加速度大小 (m/s²)');
legend('计算值', '理论值');
grid on;

% 速度分量图
subplot(5, 1, 4);
plot(t, vel(:, 1), 'r', t, vel(:, 2), 'g', t, vel(:, 3), 'b', 'LineWidth', 1.5);
title('速度分量');
xlabel('时间 (s)');
ylabel('速度 (m/s)');
legend('v_x', 'v_y', 'v_z');
grid on;

% 速度大小比较
subplot(5, 1, 5);
plot(t, vel_magnitude, 'b', t, theoretical_vel_magnitude, 'r--', 'LineWidth', 1.5);
title('速度大小');
xlabel('时间 (s)');
ylabel('速度大小 (m/s)');
legend('计算值', '理论值');
grid on;

% 显示统计信息
fprintf('加速度统计信息:\n');
fprintf('平均加速度大小: %.4f m/s²\n', mean(acc_magnitude));
fprintf('最大加速度大小: %.4f m/s²\n', max(acc_magnitude));
fprintf('最小加速度大小: %.4f m/s²\n', min(acc_magnitude));
fprintf('标准差: %.4f m/s²\n', std(acc_magnitude));