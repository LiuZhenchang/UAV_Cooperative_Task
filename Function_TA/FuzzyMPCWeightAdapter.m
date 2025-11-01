classdef FuzzyMPCWeightAdapter
    properties
        % 基准权重
        base_weights
        
        % 模糊推理系统
        fis_track
        fis_altitude
        fis_collision
        fis_vision
        
        % 调试信息
        previous_weights
        debug_mode
    end
    
    methods
        function obj = FuzzyMPCWeightAdapter()
            % 构造函数 - 初始化系统和模糊逻辑
            obj.base_weights = struct(...
                'track', 1.0, ...     % 目标跟踪
                'altitude', 0.8, ...  % 高度保持
                'collision', 1.2, ... % 机间避撞
                'vision', 1.0);       % 视线保持
            
            obj = obj.setup_fuzzy_systems();
            obj.previous_weights = obj.base_weights;
            obj.debug_mode = true;
        end
        
        function obj = setup_fuzzy_systems(obj)
            % 创建四个独立的模糊推理系统（FIS）
            
            % ===== 1. 目标跟踪权重FIS =====
            fis_track = mamfis('Name', 'TrackWeightFIS');
            
            % 输入变量
            fis_track = addInput(fis_track, [0, 100], 'Name', 'target_proximity');
            fis_track = addMF(fis_track, 'target_proximity', 'trapmf', [0 0 5 15], 'Name', 'VS');
            fis_track = addMF(fis_track, 'target_proximity', 'trimf', [10 20 30], 'Name', 'S');
            fis_track = addMF(fis_track, 'target_proximity', 'trimf', [25 40 55], 'Name', 'M');
            fis_track = addMF(fis_track, 'target_proximity', 'trimf', [50 65 80], 'Name', 'L');
            fis_track = addMF(fis_track, 'target_proximity', 'trapmf', [75 90 100 100], 'Name', 'VL');
            
            fis_track = addInput(fis_track, [0, 1], 'Name', 'collision_risk');
            fis_track = addMF(fis_track, 'collision_risk', 'trapmf', [0 0 0.1 0.3], 'Name', 'S');
            fis_track = addMF(fis_track, 'collision_risk', 'trimf', [0.2 0.4 0.5], 'Name', 'L');
            fis_track = addMF(fis_track, 'collision_risk', 'trimf', [0.4 0.6 0.7], 'Name', 'M');
            fis_track = addMF(fis_track, 'collision_risk', 'trimf', [0.6 0.8 0.9], 'Name', 'H');
            fis_track = addMF(fis_track, 'collision_risk', 'trapmf', [0.8 0.95 1 1], 'Name', 'E');
            
            fis_track = addInput(fis_track, [0, 1], 'Name', 'occlusion_level');
            fis_track = addMF(fis_track, 'occlusion_level', 'trapmf', [0 0 0.1 0.3], 'Name', 'C');
            fis_track = addMF(fis_track, 'occlusion_level', 'trimf', [0.2 0.4 0.5], 'Name', 'SL');
            fis_track = addMF(fis_track, 'occlusion_level', 'trimf', [0.4 0.6 0.7], 'Name', 'M');
            fis_track = addMF(fis_track, 'occlusion_level', 'trimf', [0.6 0.8 0.9], 'Name', 'SH');
            fis_track = addMF(fis_track, 'occlusion_level', 'trapmf', [0.8 0.95 1 1], 'Name', 'F');
            
            % 输出变量
            fis_track = addOutput(fis_track, [0.1, 10], 'Name', 'delta_track');
            fis_track = addMF(fis_track, 'delta_track', 'trapmf', [0.1 0.1 0.3 0.8], 'Name', 'VS');
            fis_track = addMF(fis_track, 'delta_track', 'trimf', [0.5 1.0 1.5], 'Name', 'S');
            fis_track = addMF(fis_track, 'delta_track', 'trimf', [1.2 2.0 3.0], 'Name', 'M');
            fis_track = addMF(fis_track, 'delta_track', 'trimf', [2.5 4.0 6.0], 'Name', 'L');
            fis_track = addMF(fis_track, 'delta_track', 'trapmf', [5.0 8.0 10 10], 'Name', 'VL');
            
            % 规则库
            rules = [...
                "If target_proximity is VL and collision_risk is S then delta_track is VL"; % 快速接近
                "If target_proximity is VS and collision_risk is S then delta_track is M";  % 精确跟踪
                "If collision_risk is E then delta_track is VS";                            % 紧急避撞
                "If occlusion_level is F then delta_track is M";                           % 视线保持
                "If target_proximity is M and collision_risk is S and occlusion_level is C then delta_track is M"; % 正常巡航
                ];
            fis_track = addRule(fis_track, rules);
            obj.fis_track = fis_track;
            
            % ===== 2. 高度保持权重FIS =====
            fis_altitude = mamfis('Name', 'AltitudeWeightFIS');
            
            % 输入变量
            fis_altitude = addInput(fis_altitude, [-20, 20], 'Name', 'altitude_error');
            fis_altitude = addMF(fis_altitude, 'altitude_error', 'trapmf', [-20 -20 -15 -5], 'Name', 'NL');
            fis_altitude = addMF(fis_altitude, 'altitude_error', 'trimf', [-10 -5 0], 'Name', 'NS');
            fis_altitude = addMF(fis_altitude, 'altitude_error', 'trimf', [-2 0 2], 'Name', 'Z');
            fis_altitude = addMF(fis_altitude, 'altitude_error', 'trimf', [0 5 10], 'Name', 'PS');
            fis_altitude = addMF(fis_altitude, 'altitude_error', 'trapmf', [5 15 20 20], 'Name', 'PL');

            fis_altitude = addInput(fis_altitude, [0, 100], 'Name', 'target_proximity');
            fis_altitude = addMF(fis_altitude, 'target_proximity', 'trapmf', [0 0 5 15], 'Name', 'VS');
            fis_altitude = addMF(fis_altitude, 'target_proximity', 'trimf', [10 20 30], 'Name', 'S');
            fis_altitude = addMF(fis_altitude, 'target_proximity', 'trimf', [25 40 55], 'Name', 'M');
            fis_altitude = addMF(fis_altitude, 'target_proximity', 'trimf', [50 65 80], 'Name', 'L');
            fis_altitude = addMF(fis_altitude, 'target_proximity', 'trapmf', [75 90 100 100], 'Name', 'VL');
            
            % 输出变量
            fis_altitude = addOutput(fis_altitude, [0.1, 10], 'Name', 'delta_altitude');
            fis_altitude = addMF(fis_altitude, 'delta_altitude', 'trapmf', [0.1 0.1 0.3 0.8], 'Name', 'VS');
            fis_altitude = addMF(fis_altitude, 'delta_altitude', 'trimf', [0.5 1.0 1.5], 'Name', 'S');
            fis_altitude = addMF(fis_altitude, 'delta_altitude', 'trimf', [1.2 2.0 3.0], 'Name', 'M');
            fis_altitude = addMF(fis_altitude, 'delta_altitude', 'trimf', [2.5 4.0 6.0], 'Name', 'L');
            fis_altitude = addMF(fis_altitude, 'delta_altitude', 'trapmf', [5.0 8.0 10 10], 'Name', 'VL');
            
            % 规则库
            rules = [...
                "If altitude_error is PL and target_proximity is M then delta_altitude is L"; % 高度修正
                "If altitude_error is NL then delta_altitude is L";                          % 高度修正
                "If altitude_error is Z then delta_altitude is S";                           % 高度良好
                "If target_proximity is VS and altitude_error is Z then delta_altitude is VS"; % 精确跟踪
                "If target_proximity is VL then delta_altitude is S";  %当目标很远时降低高度权重
                ];
            fis_altitude = addRule(fis_altitude, rules);
            obj.fis_altitude = fis_altitude;
            
            % ===== 3. 机间避撞权重FIS =====
            fis_collision = mamfis('Name', 'CollisionWeightFIS');
            
            % 输入变量
            fis_collision = addInput(fis_collision, [0, 1], 'Name', 'collision_risk');
            fis_collision = addMF(fis_collision, 'collision_risk', 'trapmf', [0 0 0.1 0.3], 'Name', 'S');
            fis_collision = addMF(fis_collision, 'collision_risk', 'trimf', [0.2 0.4 0.5], 'Name', 'L');
            fis_collision = addMF(fis_collision, 'collision_risk', 'trimf', [0.4 0.6 0.7], 'Name', 'M');
            fis_collision = addMF(fis_collision, 'collision_risk', 'trimf', [0.6 0.8 0.9], 'Name', 'H');
            fis_collision = addMF(fis_collision, 'collision_risk', 'trapmf', [0.8 0.95 1 1], 'Name', 'E');
            
            % 输出变量
            fis_collision = addOutput(fis_collision, [0.1, 10], 'Name', 'delta_collision');
            fis_collision = addMF(fis_collision, 'delta_collision', 'trapmf', [0.1 0.1 0.3 0.8], 'Name', 'VS');
            fis_collision = addMF(fis_collision, 'delta_collision', 'trimf', [0.5 1.0 1.5], 'Name', 'S');
            fis_collision = addMF(fis_collision, 'delta_collision', 'trimf', [1.2 2.0 3.0], 'Name', 'M');
            fis_collision = addMF(fis_collision, 'delta_collision', 'trimf', [2.5 4.0 6.0], 'Name', 'L');
            fis_collision = addMF(fis_collision, 'delta_collision', 'trapmf', [5.0 8.0 10 10], 'Name', 'VL');
            
            % 规则库
            rules = [...
                "If collision_risk is E then delta_collision is VL";     % 紧急避撞
                "If collision_risk is H then delta_collision is L";      % 高风险
                "If collision_risk is M then delta_collision is M";      % 中风险
                "If collision_risk is L then delta_collision is S";      % 低风险
                "If collision_risk is S then delta_collision is VS";     % 安全
                ];
            fis_collision = addRule(fis_collision, rules);
            obj.fis_collision = fis_collision;
            
            % ===== 4. 视线保持权重FIS =====
            fis_vision = mamfis('Name', 'VisionWeightFIS');
            
            % 输入变量
            fis_vision = addInput(fis_vision, [0, 1], 'Name', 'occlusion_level');
            fis_vision = addMF(fis_vision, 'occlusion_level', 'trapmf', [0 0 0.1 0.3], 'Name', 'C');
            fis_vision = addMF(fis_vision, 'occlusion_level', 'trimf', [0.2 0.4 0.5], 'Name', 'SL');
            fis_vision = addMF(fis_vision, 'occlusion_level', 'trimf', [0.4 0.6 0.7], 'Name', 'M');
            fis_vision = addMF(fis_vision, 'occlusion_level', 'trimf', [0.6 0.8 0.9], 'Name', 'SH');
            fis_vision = addMF(fis_vision, 'occlusion_level', 'trapmf', [0.8 0.95 1 1], 'Name', 'F');
            
            fis_vision = addInput(fis_vision, [0, 100], 'Name', 'target_proximity');
            fis_vision = addMF(fis_vision, 'target_proximity', 'trapmf', [0 0 5 15], 'Name', 'VS');
            fis_vision = addMF(fis_vision, 'target_proximity', 'trimf', [10 20 30], 'Name', 'S');
            fis_vision = addMF(fis_vision, 'target_proximity', 'trimf', [25 40 55], 'Name', 'M');
            fis_vision = addMF(fis_vision, 'target_proximity', 'trimf', [50 65 80], 'Name', 'L');
            fis_vision = addMF(fis_vision, 'target_proximity', 'trapmf', [75 90 100 100], 'Name', 'VL');
            
            % 输出变量
            fis_vision = addOutput(fis_vision, [0.1, 10], 'Name', 'delta_vision');
            fis_vision = addMF(fis_vision, 'delta_vision', 'trapmf', [0.1 0.1 0.3 0.8], 'Name', 'VS');
            fis_vision = addMF(fis_vision, 'delta_vision', 'trimf', [0.5 1.0 1.5], 'Name', 'S');
            fis_vision = addMF(fis_vision, 'delta_vision', 'trimf', [1.2 2.0 3.0], 'Name', 'M');
            fis_vision = addMF(fis_vision, 'delta_vision', 'trimf', [2.5 4.0 6.0], 'Name', 'L');
            fis_vision = addMF(fis_vision, 'delta_vision', 'trapmf', [5.0 8.0 10 10], 'Name', 'VL');
            
            % 规则库
            rules = [...
                "If occlusion_level is F then delta_vision is VL";      % 完全遮挡
                "If occlusion_level is SH then delta_vision is L";      % 严重遮挡
                "If occlusion_level is M then delta_vision is M";       % 中等遮挡
                "If occlusion_level is SL then delta_vision is S";      % 轻微遮挡
                "If occlusion_level is C then delta_vision is VS";      % 清晰
                "If target_proximity is VL and occlusion_level is SH then delta_vision is L"; % 远距离严重遮挡
                ];
            fis_vision = addRule(fis_vision, rules);
            obj.fis_vision = fis_vision;
        end
        
        function adjusted_weights = adjust_weights(obj, current_state, uav_states, target_info, obstacle_info)
            % 调整权重 - 主接口函数

            % 1. 计算态势指标
            target_dist = norm(current_state(1:2) - target_info.position(1:2));
            altitude_err = current_state(3) - target_info.position(3);
            min_uav_dist = obj.find_min_uav_distance(current_state, uav_states);
            occlusion = obj.estimate_occlusion(current_state, target_info, obstacle_info);
            
            % 计算碰撞风险（距离越小风险越大）
            collision_risk = max(0, 1 - min(min_uav_dist, 10)/10); % 假设安全距离10米
            
            % 模糊推理计算权重因子
            delta_track = evalfis(obj.fis_track, [target_dist, collision_risk, occlusion]);
            delta_altitude = evalfis(obj.fis_altitude, [altitude_err, target_dist]);
            delta_collision = evalfis(obj.fis_collision, collision_risk);
            delta_vision = evalfis(obj.fis_vision, [occlusion, target_dist]);
            
            % 计算最终权重
            adjusted_weights = struct(...
                'track', obj.base_weights.track * delta_track, ...
                'altitude', obj.base_weights.altitude * delta_altitude, ...
                'collision', obj.base_weights.collision * delta_collision, ...
                'vision', obj.base_weights.vision * delta_vision);
            
            % 记录并显示调试信息
            obj.previous_weights = adjusted_weights;
            
            if obj.debug_mode
                fprintf('--- 权重调整 ---\n');
                fprintf('输入: 距离=%.1fm, 高度差=%.1fm, 碰撞风险=%.2f, 遮挡度=%.2f\n', ...
                    target_dist, altitude_err, collision_risk, occlusion);
                fprintf('输出: 跟踪=%.2f, 高度=%.2f, 避撞=%.2f, 视线=%.2f\n', ...
                    adjusted_weights.track, adjusted_weights.altitude, ...
                    adjusted_weights.collision, adjusted_weights.vision);
            end
        end
        
        function plot_fis(obj)
            % 可视化模糊系统
            figure;
            subplot(2,2,1);
            plotmf(obj.fis_track, 'input', 1);
            title('目标接近度隶属函数');
            
            subplot(2,2,2);
            plotmf(obj.fis_track, 'input', 2);
            title('碰撞风险隶属函数');
            
            subplot(2,2,3);
            plotmf(obj.fis_track, 'input', 3);
            title('视线遮挡度隶属函数');
            
            subplot(2,2,4);
            plotmf(obj.fis_track, 'output', 1);
            title('跟踪权重调整因子');
            
            figure;
            gensurf(obj.fis_track);
            title('跟踪权重调整曲面');
        end

        function min_dist = find_min_uav_distance(~, current_state, uav_states)
            % 找到与最近无人机的距离
            min_dist = inf;
            for i = 1:size(uav_states, 1)
                if ~isequal(uav_states(i,:), current_state) % 排除自身
                    dist = norm(current_state(1:3) - uav_states(i,1:3));
                    if dist < min_dist
                        min_dist = dist;
                    end
                end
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

