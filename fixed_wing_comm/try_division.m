% -------------------------- 示例1：圆形轨迹 --------------------------
fprintf('=== 示例1：圆形轨迹 ===\n');
result_circle = divideTaskAreaForUAVRelay( ...
    1280000,...          % 1.28km²任务区域
    3600,...      % 最大通信时间1小时
    32,...              % 32架固定翼
    100,...        % 通信半径100m
    20,...        % 巡航速度20m/s
    50,...      % 最小转弯半径50m
    'circle',...     % 圆形轨迹
    2.0);        % 长方形母区域

% 输出信息
if strcmp(result_circle.status, 'success')
    fprintf('母区域长度：%.2f m，宽度：%.2f m\n', result_circle.parentArea.length, result_circle.parentArea.width);
    fprintf('子区域数量：%d 个，圆形轨迹半径：%.2fm\n', length(result_circle.subAreas), result_circle.subAreas(1).cruisePath.radius);
    fprintf('优化建议：\n%s\n\n', result_circle.optimization);
    % 可视化
    visualizeUAVAreaDivision(result_circle);
else
    fprintf('错误：%s\n', result_circle.errorInfo);
end

% -------------------------- 示例2：8字型轨迹 --------------------------
fprintf('\n=== 示例2：8字型轨迹 ===\n');
result_figure8 = divideTaskAreaForUAVRelay( ...
    1280000,...          % 1.28km²任务区域
    3600,...      % 最大通信时间1小时
    4,...              % 4架固定翼
    100,...        % 通信半径100m
    20,...        % 巡航速度20m/s
    50,...      % 最小转弯半径50m
    'figure8',...    % 8字型轨迹
    2.0...        % 长方形母区域
);
% 输出信息
if strcmp(result_figure8.status, 'success')
    fprintf('母区域长度：%.2f m，宽度：%.2f m\n', result_figure8.parentArea.length, result_figure8.parentArea.width);
    fprintf('子区域数量：%d 个，8字型单个圆半径：%.2fm\n', length(result_figure8.subAreas), result_figure8.subAreas(1).cruisePath.singleRadius);
    fprintf('优化建议：\n%s\n\n', result_figure8.optimization);
    % 可视化（新建窗口）
    visualizeUAVAreaDivision(result_figure8);
else
    fprintf('错误：%s\n', result_figure8.errorInfo);
end