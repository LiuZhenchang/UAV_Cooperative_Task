function curvature = calculateCurvature(points)
% 使用三点法计算轨迹曲率
% 输入：points - N×2矩阵，包含轨迹点的x,y坐标
% 输出：curvature - N×1向量，每个点的曲率（边界点为NaN）

N = size(points, 1);
curvature = NaN(N, 1);  % 初始化曲率数组

% 如果点数少于3，无法计算曲率
if N < 3
    warning('轨迹点少于3个，无法计算曲率');
    return;
end

% 遍历内部点（从第2个点到倒数第2个点）
for i = 2:(N-1)
    % 获取三个连续点
    P1 = points(i-1, :);
    P2 = points(i,   :);
    P3 = points(i+1, :);
    
    % 计算向量
    vec12 = P2 - P1;  % P1到P2的向量
    vec23 = P3 - P2;  % P2到P3的向量
    
    % 计算叉积（二维叉积标量）
    cross_product = vec12(1)*vec23(2) - vec12(2)*vec23(1);
    
    % 计算各边长度平方
    d12_sq = sum(vec12.^2);
    d23_sq = sum(vec23.^2);
    d13_sq = sum((P3 - P1).^2);
    
    % 计算分母项
    denom = sqrt(d12_sq * d23_sq * d13_sq);
    
    % 避免除以零（当三点共线时）
    if abs(denom) < eps
        curvature(i) = 0;
    else
        % 计算带符号曲率
        curvature(i) = 2 * cross_product / denom;
    end
end

% 可选：计算绝对曲率
curvature = abs(curvature);
end