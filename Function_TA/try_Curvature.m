% 示例1：创建三角形轨迹
points = [0, 0; 0, 0; 0, 0; 3, 1; 4, 0];
curvature = calculateCurvature(points);

% 可视化结果
figure;
subplot(2,1,1);
plot(points(:,1), points(:,2), '-o');
title('轨迹');
axis equal;

subplot(2,1,2);
plot(curvature, '-o');
title('曲率');
xlabel('点索引');
ylabel('曲率');

% 示例2：圆形轨迹
theta = linspace(0, 2*pi, 100)';
radius = 5;
circle = [radius*cos(theta), radius*sin(theta)];
circle_curvature = calculateCurvature(circle);

% 理论曲率应为1/radius
fprintf('圆形轨迹曲率均值: %.4f (理论值: %.4f)\n', ...
        nanmean(circle_curvature), 1/radius);