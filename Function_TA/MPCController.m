%% MPC控制器集成
classdef MPCController
    properties
        fuzzy_adapter
        model_params
        prediction_horizon
        control_horizon
    end
    
    methods
        function obj = MPCController()
            % 构造函数
            obj.fuzzy_adapter = FuzzyMPCWeightAdapter();
            obj.model_params = struct('mass', 1.5, 'drag', 0.2); % 无人机模型参数
            obj.prediction_horizon = 10;
            obj.control_horizon = 5;
        end
        
        function control = solve_mpc(obj, current_state, target_info, uav_states, obstacle_info)
            % 模糊权重调整            
                       
            % 2. 通过模糊逻辑得到被调整的权重
            adjusted_weights = obj.fuzzy_adapter.adjust_weights(...
                current_state, uav_states, target_info, obstacle_info);
            
            % 3. 构建MPC问题并求解
            control = obj.solve_optimization(current_state, target_info, ...
                uav_states, obstacle_info, adjusted_weights);
        end
        
        
        
        function control = solve_optimization(obj, current_state, target_info, ...
                uav_states, obstacle_info, weights)
            % MPC优化求解（简化版）
            % 实际应用中应使用更完整的优化求解器
            
            % 定义优化问题
            options = optimoptions('fmincon', 'Display', 'off', ...
                'Algorithm', 'sqp', 'MaxIterations', 100);
            
            % 初始控制序列
            u0 = zeros(obj.control_horizon, 3);
            
            % 优化求解
            control_seq = fmincon(@(u) obj.cost_function(u, current_state, target_info, ...
                uav_states, obstacle_info, weights), ...
                u0, [], [], [], [], [], [], [], options);
            
            % 返回第一个控制量
            control = control_seq(1,:);
        end
        
        function J = cost_function(obj, u, current_state, target_info, ...
                uav_states, obstacle_info, weights)
            % MPC代价函数
            
            % 预测状态
            states = obj.predict_trajectory(current_state, u);
            
            % 1. 目标跟踪代价
            target_pos = target_info.position;
            track_cost = 0;
            for i = 1:size(states, 1)
                pos_error = states(i,1:3) - target_pos;
                track_cost = track_cost + weights.track * sum(pos_error.^2);
            end
            
            % 2. 高度保持代价
            altitude_cost = 0;
            for i = 1:size(states, 1)
                alt_error = states(i,3) - target_pos(3);
                altitude_cost = altitude_cost + weights.altitude * alt_error^2;
            end
            
            % 3. 避撞代价
            collision_cost = 0;
            for i = 1:size(states, 1)
                for j = 1:size(uav_states, 1)
                    if ~isequal(uav_states(j,:), current_state) % 排除自身
                        dist = norm(states(i,1:3) - uav_states(j,1:3));
                        if dist < 5 % 安全距离
                            collision_cost = collision_cost + weights.collision * (5 - dist)^2;
                        end
                    end
                end
            end
            
            % 4. 视线保持代价
            vision_cost = 0;
            for i = 1:size(states, 1)
                occlusion = obj.estimate_occlusion(states(i,:), target_info, obstacle_info);
                vision_cost = vision_cost + weights.vision * occlusion;
            end
            
            % 控制量代价（平滑性）
            control_cost = 0.01 * sum(u(:).^2);
            
            % 总代价
            J = track_cost + altitude_cost + collision_cost + vision_cost + control_cost;
        end
        
        function states = predict_trajectory(obj, current_state, u)
            % 简化版轨迹预测（实际应使用更精确的动力学模型）
            
            dt = 0.1; % 时间步长
            states = zeros(obj.prediction_horizon, length(current_state));
            state = current_state;
            
            for i = 1:obj.prediction_horizon
                % 简化动力学模型：x_{k+1} = x_k + v_k*dt + 0.5*a*dt^2
                control_idx = min(i, size(u,1));
                acceleration = u(control_idx,:);
                
                % 更新状态
                if i > 1
                    velocity = (state(1:3) - states(i-1,1:3))/dt;
                else
                    velocity = [0, 0, 0];
                end
                
                velocity = velocity + acceleration * dt;
                state(1:3) = state(1:3) + velocity * dt;
                
                states(i,:) = state;
            end
        end

        function occlusion = estimate_occlusion(obj, current_state, target_info, obstacle_info)
            % 简化版视线遮挡估计
            % 实际应用中应使用更复杂的几何计算
            
            total_obstacles = size(obstacle_info, 1);
            if total_obstacles == 0
                occlusion = 0;
                return;
            end
            
            % 计算视线向量
            line_of_sight = target_info.position - current_state(1:3);
            line_length = norm(line_of_sight);
            
            % 检查每个障碍物
            occlusion_factor = 0;
            for i = 1:total_obstacles
                % 计算障碍物到视线的距离
                obstacle_pos = obstacle_info(i).position;
                dist_to_line = obj.point_to_line_distance(obstacle_pos, current_state(1:3), target_info.position);
                
                % 如果距离小于障碍物半径，则存在遮挡
                if dist_to_line < obstacle_info(i).radius
                    % 计算遮挡程度（简化模型）
                    occlusion_factor = occlusion_factor + ...
                        min(1, obstacle_info(i).radius / (dist_to_line + eps));
                end
            end
            
            occlusion = min(1, occlusion_factor / total_obstacles);
        end

        %% 辅助函数
        function dist = point_to_line_distance(~, point, line_start, line_end)
            % 计算点到直线的最短距离
            line_vec = line_end - line_start;
            point_vec = point - line_start;
            line_len = norm(line_vec);
            line_unitvec = line_vec / (line_len + eps);
            
            % 投影长度
            projection = dot(point_vec, line_unitvec);
            
            if projection < 0
                % 最近点是起点
                closest_point = line_start;
            elseif projection > line_len
                % 最近点是终点
                closest_point = line_end;
            else
                % 线上最近点
                closest_point = line_start + line_unitvec * projection;
            end
            
            dist = norm(point - closest_point);
        end

    end
end



