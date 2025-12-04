function TAR = TAR_Movement(TAR,time,map,OBS)
[~,TAR_num]=size(TAR);

for i=1:TAR_num
    % TAR(i).vel=0;
    %% Update obstacle positions
    TAR(i).history_position(time.step,1)=TAR(i).x;
    TAR(i).history_position(time.step,2)=TAR(i).y;
    % TAR(i).yaw=TAR(i).yaw+0.1*time.delta;  %通过保持恒定偏航角速率使目标转圈
    % TAR(i).x=TAR(i).x+1*TAR(i).vel*cos(TAR(i).yaw)*time.delta;
    % TAR(i).y=TAR(i).y+1*TAR(i).vel*sin(TAR(i).yaw)*time.delta;
    
    %% 生成随机目标轨迹，目标的加速度随机且方向随机，并有避障和边界约束
    
    % % 设置随机种子以便重现结果
    % rng(42); % 可以更改这个数字获得不同的随机轨迹

    % 随机加速度变化
    max_acceleration=TAR(i).acc;
    acc_magnitude = max_acceleration * (2*rand()-1);
    acc_angle = 2*pi*rand();
    current_acc = acc_magnitude * [cos(acc_angle); sin(acc_angle)];
    
    % 限制加速度大小
    if norm(current_acc) > max_acceleration
        current_acc = current_acc / norm(current_acc) * max_acceleration;
    end
    
    % 更新速度
    TAR(i).vel_current = TAR(i).vel_current + current_acc * time.delta;
    
    % 限制速度范围
    max_speed=TAR(i).vel_max;
    min_speed=-TAR(i).vel_max;
    speed = norm(TAR(i).vel_current);
    if speed > max_speed
        TAR(i).vel_current = TAR(i).vel_current / speed * max_speed;
    elseif speed < min_speed
        TAR(i).vel_current = TAR(i).vel_current / speed * min_speed;
    end

    % 预测新位置
    TAR(i).x = TAR(i).x + TAR(i).vel_current(1) * time.delta;
    TAR(i).y = TAR(i).y + TAR(i).vel_current(2) * time.delta;

    % 边界约束处理
    TAR(i).x  = min(max(TAR(i).x, map.x_min+100), map.x_max-100);
    TAR(i).y  = min(max(TAR(i).y, map.y_min+50), map.y_max-50);

    %% 障碍物避让处理
    avoid_direction = [0; 0];
    for i_obs = 1:size(OBS, 2)
        obs_center = [OBS(i_obs).x,OBS(i_obs).y];
        obs_radius = OBS(i_obs).r;
        
        % 计算到障碍物的距离
        new_pos=[TAR(i).x,TAR(i).y];
        dist_to_obs = norm(new_pos - obs_center);
        
        % 如果距离小于安全距离（障碍物半径+缓冲距离）
        if dist_to_obs < obs_radius + 10 % 10米缓冲距离

            % 计算避让方向（远离障碍物中心）
            avoid_dir = (new_pos - obs_center) / dist_to_obs;
            
            % 计算避让强度（距离越近，避让越强）
            avoid_strength = min(1, (obs_radius + 10 - dist_to_obs) / 10);
            
            % 累加避让方向
            avoid_direction = avoid_direction + avoid_strength * avoid_dir';
        end
    end
    
    % 如果有避让方向，调整速度和位置
    if norm(avoid_direction) > 0
        % 归一化避让方向
        avoid_direction = avoid_direction / norm(avoid_direction);
        
        % 调整速度方向（混合原方向和避让方向）
        TAR(i).vel_current = 0.2 * TAR(i).vel_current + 0.8 * norm(TAR(i).vel_current) * avoid_direction;
        
        % 重新计算位置（沿新方向）
        new_pos = new_pos + TAR(i).vel_current' * time.delta;
        
        % 再次应用边界约束
        TAR(i).x  = min(max(new_pos(1), map.x_min+100), map.x_max-100);
        TAR(i).y  = min(max(new_pos(2), map.y_min+50), map.y_max-80);

    end    
    %同时更新目标的网格坐标
    TAR(i).xg=ceil(TAR(i).x/map.grid_size);
    TAR(i).yg=ceil(TAR(i).y/map.grid_size);
end
end

