% --- 1. 设置无人机和云台参数 ---
% 创建一个uav结构体
uav.x = 50;         % 无人机世界坐标X (米)
uav.y = 100;        % 无人机世界坐标Y (米)
uav.z = 200;        % 无人机高度 (米)
uav.yaw = deg2rad(60); % 无人机偏航角 (弧度)
uav.theta = deg2rad(0); % 无人机俯仰角 (通常为0)

% 云台参数
uav.phi_g = deg2rad(10);     % 云台横滚角 (通常为0)
uav.theta_g = deg2rad(-10); % 云台俯仰角 (-90度为垂直向下)
uav.psi_g = deg2rad(15);   % 云台相对偏航角

% 相机视场
uav.HFOV = deg2rad(30); % 水平视场角
uav.VFOV = deg2rad(20); % 垂直视场角


% --- 2. 调用您的函数计算椭圆参数 ---
[ai, bi, shifta, shiftb, A, B, C] = ellipse_cal(uav)


% --- 3. 修正中心点计算 ---
% total_psi_rad = uav.yaw + uav.psi_g; % 总偏航角

% 假设 shifta 是沿着相机俯仰方向的投影中心偏移
% 假设 shiftb 是沿着相机横滚方向的投影中心偏移
% 这两个偏移量构成的矢量需要被旋转
rotated_shift_x = shifta ; % - shiftb * sin(total_psi_rad);
rotated_shift_y = shifta ; % + shiftb * cos(total_psi_rad);
% 注意：您的 shiftb 计算方式比较特殊，这里假设它引起的侧向偏移为0或已包含在模型内

center_x = uav.x + rotated_shift_x;
center_y = uav.y + rotated_shift_y;


% --- 4. 使用 fimplicit 绘制椭圆 ---
figure;
hold on;
grid on;
xlim([-200 200]);
ylim([-200 200]);

% 定义隐式方程

% 一个更稳妥的方式是重新定义方程为 (x'/ai)^2 + (y'/bi)^2 = 1, 其中x',y'是旋转坐标
% A,B,C的定义是正确的，等式右边应该是1
ellipse_eq_final = @(x, y) A * (x - center_x).^2 + B * (x - center_x) .* (y - center_y) + C * (y - center_y).^2 - 1;

% 绘制椭圆
fimplicit(ellipse_eq_final, 'LineWidth', 2);

% 绘制无人机位置和椭圆中心
plot(uav.x, uav.y, 'b+', 'MarkerSize', 10, 'LineWidth', 2);
plot(center_x, center_y, 'r.', 'MarkerSize', 15);

% 添加图例和标签
legend('椭圆视场投影', '无人机位置 (X,Y)', '投影中心');
title('相机椭圆视场地面投影');
xlabel('世界坐标 X (米)');
ylabel('世界坐标 Y (米)');