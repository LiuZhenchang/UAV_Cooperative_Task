function [acceleration, acceleration_magnitude,vel,vel_magnitude] = cal_Acceleration(position)
    % 使用中心差分法从无人机位置计算加速度
    % 输入:
    %   position: N×3 矩阵，包含无人机的位置数据 [x, y, z]
    %   time: N×1 向量，对应的时间戳
    % 输出:
    %   acceleration: N×3 矩阵，加速度向量 [ax, ay, az]
    %   acceleration_magnitude: N×1 向量，加速度大小
    
    % 检查输入数据
    if size(position, 2) ~= 2
        error('位置数据应为N×2矩阵 [x, y]');
    end
    
    % if length(time) ~= size(position, 1)
    %     error('时间向量长度应与位置数据行数一致');
    % end
    
    n = size(position, 1);
    acceleration = zeros(n, 2);
    vel = zeros(n, 2);
    delta=1;
    % 处理边界点 - 使用前向/后向差分
    if n > 1
        % 第一个点：前向差分
        dt1 = delta;  %time(2) - time(1);
        if dt1 > 0
            velocity1 = (position(2, :) - position(1, :)) / dt1;
            acceleration(1, :) = velocity1 / dt1; % 近似加速度
            vel(1, :) = velocity1; % 近似速度
        end
        
        % 最后一个点：后向差分
        dt_end = delta;  %time(end) - time(end-1);
        if dt_end > 0
            velocity_end = (position(end, :) - position(end-1, :)) / dt_end;
            acceleration(end, :) = velocity_end / dt_end; % 近似加速度
            vel(end, :) = velocity_end; % 近似速度
        end
    end
    
    % 中间点使用中心差分法
    for i = 2:n-1
        dt_prev = delta;  %time(i) - time(i-1);
        dt_next = delta;  %time(i+1) - time(i);
        
        % 确保时间间隔有效
        if dt_prev <= 0 || dt_next <= 0
            acceleration(i, :) = [0, 0, 0];
            continue;
        end
        
        % 计算速度
        vel_prev = (position(i, :) - position(i-1, :)) / dt_prev;
        vel_next = (position(i+1, :) - position(i, :)) / dt_next;
        
        % 中心差分计算加速度
        dt_center = delta/2;  %(time(i+1) - time(i-1)) / 2;
        acceleration(i, :) = (vel_next - vel_prev) / dt_center;
        vel(i, :) = (position(i+1, :) - position(i-1, :)) / (dt_next+dt_prev);
    end
    
    % 计算加速度大小
    acceleration_magnitude = sqrt(sum(acceleration.^2, 2));
    % 计算速度大小
    vel_magnitude = sqrt(sum(vel.^2, 2));
end