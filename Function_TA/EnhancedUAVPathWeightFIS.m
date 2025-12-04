classdef EnhancedUAVPathWeightFIS
    properties
        fis  % 多输入多输出模糊推理系统
    end
    
    methods
        function obj = EnhancedUAVPathWeightFIS()
            % 构造函数 - 创建增强版MIMO模糊推理系统
            obj.fis = mamfis('Name', 'EnhancedUAVPathWeightMIMO_FIS');
            obj = obj.setup_enhanced_mimo_fis();
        end
        
        function obj = setup_enhanced_mimo_fis(obj)
            % 设置增强版MIMO模糊推理系统（7输入8输出）
            
            %% === 输入变量定义 ===
            
            % 输入1: 目标接近度 (0-200米)
            obj.fis = addInput(obj.fis, [0, 200], 'Name', 'target_proximity');
            obj.fis = addMF(obj.fis, 'target_proximity', 'trapmf', [0 0 10 25], 'Name', 'VS');  % 非常近
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [15 35 55], 'Name', 'S');     % 近
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [40 65 90], 'Name', 'M');     % 中等
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [75 100 125], 'Name', 'L');   % 远
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [110 135 160], 'Name', 'VL');  % 非常远
            obj.fis = addMF(obj.fis, 'target_proximity', 'trapmf', [150 175 200 200], 'Name', 'EL'); % 极远
            
            % 输入2: 目标速度 (0-20米/秒)
            obj.fis = addInput(obj.fis, [0, 20], 'Name', 'target_speed');
            obj.fis = addMF(obj.fis, 'target_speed', 'trapmf', [0 0 2 4], 'Name', 'ES');       % 极慢
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [3 6 9], 'Name', 'VS');      % 非常慢
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [8 11 14], 'Name', 'S');         % 慢
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [13 15 17], 'Name', 'M');     % 中等
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [16 18 19], 'Name', 'F');         % 快
            obj.fis = addMF(obj.fis, 'target_speed', 'trapmf', [18 19 20 20], 'Name', 'EF');    % 极快
            
            % 输入3: 协同无人机数量 (0-3)
            obj.fis = addInput(obj.fis, [0, 3], 'Name', 'cooperative_uavs');
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [0 0 0.3 0.8], 'Name', 'N');  % 无
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trimf', [0.5 1 1.5], 'Name', 'F');     % 少
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trimf', [1.2 1.8 2.3], 'Name', 'M');  % 中等
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [2 2.5 3 3], 'Name', 'H');   % 多
            
            % 输入4: 障碍物遮挡程度 (0-1)
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'occlusion_level');
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trapmf', [0 0 0.05 0.15], 'Name', 'NC'); % 无遮挡
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trimf', [0.1 0.25 0.4], 'Name', 'VL');   % 非常低
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trimf', [0.3 0.45 0.6], 'Name', 'L');    % 低
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trimf', [0.5 0.65 0.8], 'Name', 'M');    % 中等
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trimf', [0.7 0.85 0.95], 'Name', 'H');    % 高
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trapmf', [0.9 0.95 1 1], 'Name', 'VH');  % 非常高
            
            % 输入5: 避撞风险 (0-1)
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'collision_risk');
            obj.fis = addMF(obj.fis, 'collision_risk', 'trapmf', [0 0 0.05 0.15], 'Name', 'VS');  % 非常安全
            obj.fis = addMF(obj.fis, 'collision_risk', 'trimf', [0.1 0.25 0.4], 'Name', 'S');     % 安全
            obj.fis = addMF(obj.fis, 'collision_risk', 'trimf', [0.3 0.45 0.6], 'Name', 'L');     % 低风险
            obj.fis = addMF(obj.fis, 'collision_risk', 'trimf', [0.5 0.65 0.8], 'Name', 'M');     % 中等风险
            obj.fis = addMF(obj.fis, 'collision_risk', 'trimf', [0.7 0.85 0.95], 'Name', 'H');     % 高风险
            obj.fis = addMF(obj.fis, 'collision_risk', 'trapmf', [0.9 0.95 1 1], 'Name', 'VH');   % 非常高风险
            
            % 输入6: 高度误差 (0-100米)
            obj.fis = addInput(obj.fis, [0, 100], 'Name', 'altitude_error');
            obj.fis = addMF(obj.fis, 'altitude_error', 'trapmf', [0 0 2 8], 'Name', 'VS');       % 非常小
            obj.fis = addMF(obj.fis, 'altitude_error', 'trimf', [5 15 25], 'Name', 'S');         % 小
            obj.fis = addMF(obj.fis, 'altitude_error', 'trimf', [20 35 50], 'Name', 'M');        % 中等
            obj.fis = addMF(obj.fis, 'altitude_error', 'trimf', [45 60 75], 'Name', 'L');        % 大
            obj.fis = addMF(obj.fis, 'altitude_error', 'trimf', [70 85 95], 'Name', 'VL');        % 非常大
            obj.fis = addMF(obj.fis, 'altitude_error', 'trapmf', [90 95 100 100], 'Name', 'EL');  % 极大
            
            % 输入7: 环航需求度 (0-1)
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'circular_requirement');
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trapmf', [0 0 0.1 0.25], 'Name', 'VL'); % 非常低
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trimf', [0.2 0.35 0.5], 'Name', 'L');    % 低
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trimf', [0.4 0.55 0.7], 'Name', 'M');   % 中等
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trimf', [0.65 0.8 0.9], 'Name', 'H');    % 高
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trapmf', [0.85 0.92 1 1], 'Name', 'VH'); % 非常高
            
            %% === 输出变量定义 (8个输出) ===
            
            % 输出1: 目标跟踪权重调整 (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_track');
            obj.fis = addMF(obj.fis, 'delta_track', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_track', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_track', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_track', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_track', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_track', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % 输出2: 高度保持权重调整 (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_altitude');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % 输出3: 碰撞避免权重调整 (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_collision');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % 输出4: 视野障碍权重调整 (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_vision');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % 输出5: 能量效率权重调整 (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_energy');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % 输出6: 协同视角权重调整 (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_co_view');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % 输出7: 速度一致性权重调整 (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_velocity');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % 输出8: 环航跟踪权重调整 (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_circular');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            %% === 扩展版模糊规则库 (7输入8输出) ===
            % 规则格式: [输入1, 输入2, 输入3, 输入4, 输入5, 输入6, 输入7, 输出1, 输出2, 输出3, 输出4, 输出5, 输出6, 输出7, 输出8, 权重, 连接符]
            
            rules = [
                % === 规则组1: 精确跟踪场景 (近距离慢速目标) ===
                % 近距离 + 极慢/非常慢速度 + 低环航需求 -> 极高跟踪权重, 高环航权重
                1 1 0 0 0 0 0 6 3 2 2 3 2 3 5 1 1;  % VS距离, ES速度 -> EH, M, S, S, M, S, M, H
                1 2 0 0 0 0 0 6 3 2 2 3 2 3 5 1 1;  % VS距离, VS速度 -> EH, M, S, S, M, S, M, H
                2 1 0 0 0 0 0 5 3 2 2 3 2 3 5 1 1;  % S距离, ES速度 -> VH, M, S, S, M, S, M, H
                2 2 0 0 0 0 0 5 3 2 2 3 2 3 5 1 1;  % S距离, VS速度 -> VH, M, S, S, M, S, M, H
                1 1 0 0 0 0 4 6 3 2 2 3 2 3 6 1 1;  % VS距离, ES速度, H环航需求 -> EH, M, S, S, M, S, M, EH
                1 2 0 0 0 0 4 6 3 2 2 3 2 3 6 1 1;  % VS距离, VS速度, H环航需求 -> EH, M, S, S, M, S, M, EH
                
                % === 规则组2: 高速跟踪场景 (近距离快速目标) ===
                % 近距离 + 快速/极快速度 -> 高跟踪权重, 高速度一致性, 低环航权重
                1 5 0 0 0 0 0 5 3 2 2 2 2 5 2 1 1;  % VS距离, F速度 -> VH, M, S, S, S, S, VH, S
                1 6 0 0 0 0 0 5 3 2 2 2 2 6 2 1 1;  % VS距离, EF速度 -> VH, M, S, S, S, S, EH, S
                2 5 0 0 0 0 0 4 3 2 2 2 2 5 2 1 1;  % S距离, F速度 -> H, M, S, S, S, S, VH, S
                2 6 0 0 0 0 0 4 3 2 2 2 2 6 2 1 1;  % S距离, EF速度 -> H, M, S, S, S, S, EH, S
                1 5 0 0 0 0 1 5 3 2 2 2 2 5 1 1 1;  % VS距离, F速度, VL环航需求 -> VH, M, S, S, S, S, VH, VL
                1 6 0 0 0 0 1 5 3 2 2 2 2 6 1 1 1;  % VS距离, EF速度, VL环航需求 -> VH, M, S, S, S, S, EH, VL
                
                % === 规则组3: 中等距离跟踪场景 ===
                % 中等距离 + 中等速度 -> 平衡权重策略
                3 4 0 0 0 0 0 4 3 3 3 3 3 4 4 1 1;  % M距离, M速度 -> H, M, M, M, M, M, H, H
                3 3 0 0 0 0 0 4 3 3 3 3 3 3 4 1 1;  % M距离, S速度 -> H, M, M, M, M, M, M, H
                3 5 0 0 0 0 0 4 3 3 3 3 3 5 3 1 1;  % M距离, F速度 -> H, M, M, M, M, M, VH, M
                4 4 0 0 0 0 0 3 3 3 3 3 3 4 4 1 1;  % L距离, M速度 -> M, M, M, M, M, M, H, H
                4 3 0 0 0 0 0 3 3 3 3 3 3 3 4 1 1;  % L距离, S速度 -> M, M, M, M, M, M, M, H
                
                % === 规则组4: 远距离跟踪场景 ===
                % 远距离 + 慢速 -> 高环航权重, 高能量效率, 中等跟踪权重
                5 1 0 0 0 0 0 3 3 2 2 4 2 2 5 1 1;  % VL距离, ES速度 -> M, M, S, S, H, S, S, VH
                5 2 0 0 0 0 0 3 3 2 2 4 2 2 5 1 1;  % VL距离, VS速度 -> M, M, S, S, H, S, S, VH
                6 1 0 0 0 0 0 2 3 2 2 4 2 2 5 1 1;  % EL距离, ES速度 -> S, M, S, S, H, S, S, VH
                6 2 0 0 0 0 0 2 3 2 2 4 2 2 5 1 1;  % EL距离, VS速度 -> S, M, S, S, H, S, S, VH
                5 1 0 0 0 0 4 3 3 2 2 4 2 2 6 1 1;  % VL距离, ES速度, H环航需求 -> M, M, S, S, H, S, S, EH
                5 2 0 0 0 0 4 3 3 2 2 4 2 2 6 1 1;  % VL距离, VS速度, H环航需求 -> M, M, S, S, H, S, S, EH
                
                % === 规则组5: 高遮挡场景 ===
                % 高遮挡 + 任何距离 -> 高视野权重, 高碰撞避免权重
                0 0 0 5 0 0 0 2 3 4 5 3 3 3 3 1 1;  % H遮挡 -> S, M, H, VH, M, M, M, M
                0 0 0 6 0 0 0 2 3 5 6 3 3 3 3 1 1;  % VH遮挡 -> S, M, VH, EH, M, M, M, M
                1 0 0 5 0 0 0 3 3 4 5 3 3 3 3 1 1;  % VS距离, H遮挡 -> M, M, H, VH, M, M, M, M
                2 0 0 5 0 0 0 3 3 4 5 3 3 3 3 1 1;  % S距离, H遮挡 -> M, M, H, VH, M, M, M, M
                3 0 0 5 0 0 0 3 3 4 5 3 3 3 3 1 1;  % M距离, H遮挡 -> M, M, H, VH, M, M, M, M
                4 0 0 5 0 0 0 3 3 4 5 3 3 3 3 1 1;  % L距离, H遮挡 -> M, M, H, VH, M, M, M, M
                
                % === 规则组6: 高风险场景 ===
                % 高风险 + 任何条件 -> 高碰撞避免权重, 保守跟踪策略
                0 0 0 0 5 0 0 2 3 5 3 3 3 3 2 1 1;  % H风险 -> S, M, VH, M, M, M, M, S
                0 0 0 0 6 0 0 2 3 6 3 3 3 3 2 1 1;  % VH风险 -> S, M, EH, M, M, M, M, S
                1 0 0 0 5 0 0 3 3 5 3 3 3 3 2 1 1;  % VS距离, H风险 -> M, M, VH, M, M, M, M, S
                2 0 0 0 5 0 0 3 3 5 3 3 3 3 2 1 1;  % S距离, H风险 -> M, M, VH, M, M, M, M, S
                3 0 0 0 5 0 0 3 3 5 3 3 3 3 2 1 1;  % M距离, H风险 -> M, M, VH, M, M, M, M, S
                4 0 0 0 5 0 0 3 3 5 3 3 3 3 2 1 1;  % L距离, H风险 -> M, M, VH, M, M, M, M, S
                
                % === 规则组7: 高遮挡高风险组合场景 ===
                % 高遮挡 + 高风险 -> 极高安全权重, 极低跟踪权重
                0 0 0 5 5 0 0 1 3 6 6 3 3 3 1 1 1;  % H遮挡, H风险 -> VL, M, EH, EH, M, M, M, VL
                0 0 0 6 5 0 0 1 3 6 6 3 3 3 1 1 1;  % VH遮挡, H风险 -> VL, M, EH, EH, M, M, M, VL
                0 0 0 5 6 0 0 1 3 6 6 3 3 3 1 1 1;  % H遮挡, VH风险 -> VL, M, EH, EH, M, M, M, VL
                0 0 0 6 6 0 0 1 3 6 6 3 3 3 1 1 1;  % VH遮挡, VH风险 -> VL, M, EH, EH, M, M, M, VL
                1 0 0 5 5 0 0 2 3 6 6 3 3 3 1 1 1;  % VS距离, H遮挡, H风险 -> S, M, EH, EH, M, M, M, VL
                2 0 0 5 5 0 0 2 3 6 6 3 3 3 1 1 1;  % S距离, H遮挡, H风险 -> S, M, EH, EH, M, M, M, VL
                
                % === 规则组8: 多机协同场景 ===
                % 多无人机 + 中等距离 -> 高协同权重, 高碰撞避免权重
                0 0 3 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % M协同 -> M, M, H, M, M, VH, M, M
                0 0 4 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % H协同 -> M, M, H, M, M, VH, M, M
                3 0 3 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % M距离, M协同 -> M, M, H, M, M, VH, M, M
                4 0 3 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % L距离, M协同 -> M, M, H, M, M, VH, M, M
                3 0 4 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % M距离, H协同 -> M, M, H, M, M, VH, M, M
                4 0 4 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % L距离, H协同 -> M, M, H, M, M, VH, M, M
                
                % === 规则组9: 大高度误差场景 ===
                % 大高度误差 -> 高高度保持权重, 降低其他非关键权重
                0 0 0 0 0 5 0 2 5 2 2 2 2 2 2 1 1;  % L误差 -> S, VH, S, S, S, S, S, S
                0 0 0 0 0 6 0 2 6 2 2 2 2 2 2 1 1;  % VL误差 -> S, EH, S, S, S, S, S, S
                1 0 0 0 0 5 0 3 5 2 2 2 2 2 2 1 1;  % VS距离, L误差 -> M, VH, S, S, S, S, S, S
                2 0 0 0 0 5 0 3 5 2 2 2 2 2 2 1 1;  % S距离, L误差 -> M, VH, S, S, S, S, S, S
                3 0 0 0 0 5 0 3 5 2 2 2 2 2 2 1 1;  % M距离, L误差 -> M, VH, S, S, S, S, S, S
                4 0 0 0 0 5 0 3 5 2 2 2 2 2 2 1 1;  % L距离, L误差 -> M, VH, S, S, S, S, S, S
                
                % === 规则组10: 高环航需求场景 ===
                % 高环航需求 + 慢速 -> 极高环航权重, 高跟踪权重
                0 1 0 0 0 0 4 4 3 2 2 3 2 2 6 1 1;  % ES速度, H环航需求 -> H, M, S, S, M, S, S, EH
                0 2 0 0 0 0 4 4 3 2 2 3 2 2 6 1 1;  % VS速度, H环航需求 -> H, M, S, S, M, S, S, EH
                0 1 0 0 0 0 5 4 3 2 2 3 2 2 6 1 1;  % ES速度, VH环航需求 -> H, M, S, S, M, S, S, EH
                0 2 0 0 0 0 5 4 3 2 2 3 2 2 6 1 1;  % VS速度, VH环航需求 -> H, M, S, S, M, S, S, EH
                1 1 0 0 0 0 4 5 3 2 2 3 2 2 6 1 1;  % VS距离, ES速度, H环航需求 -> VH, M, S, S, M, S, S, EH
                1 2 0 0 0 0 4 5 3 2 2 3 2 2 6 1 1;  % VS距离, VS速度, H环航需求 -> VH, M, S, S, M, S, S, EH
                
                % === 规则组11: 低环航需求场景 ===
                % 低环航需求 + 快速 -> 低环航权重, 高速度一致性权重
                0 5 0 0 0 0 1 4 3 2 2 2 2 5 1 1 1;  % F速度, VL环航需求 -> H, M, S, S, S, S, VH, VL
                0 6 0 0 0 0 1 4 3 2 2 2 2 6 1 1 1;  % EF速度, VL环航需求 -> H, M, S, S, S, S, EH, VL
                0 5 0 0 0 0 2 4 3 2 2 2 2 5 2 1 1;  % F速度, L环航需求 -> H, M, S, S, S, S, VH, S
                0 6 0 0 0 0 2 4 3 2 2 2 2 6 2 1 1;  % EF速度, L环航需求 -> H, M, S, S, S, S, EH, S
                1 5 0 0 0 0 1 5 3 2 2 2 2 5 1 1 1;  % VS距离, F速度, VL环航需求 -> VH, M, S, S, S, S, VH, VL
                1 6 0 0 0 0 1 5 3 2 2 2 2 6 1 1 1;  % VS距离, EF速度, VL环航需求 -> VH, M, S, S, S, S, EH, VL
                
                % === 规则组12: 能量优化场景 ===
                % 远距离 + 中等速度 + 低风险 -> 高能量效率权重
                5 4 0 0 1 0 0 2 3 2 2 5 2 3 3 1 1;  % VL距离, M速度, S风险 -> S, M, S, S, VH, S, M, M
                6 4 0 0 1 0 0 2 3 2 2 5 2 3 3 1 1;  % EL距离, M速度, S风险 -> S, M, S, S, VH, S, M, M
                5 3 0 0 1 0 0 2 3 2 2 5 2 3 3 1 1;  % VL距离, S速度, S风险 -> S, M, S, S, VH, S, M, M
                6 3 0 0 1 0 0 2 3 2 2 5 2 3 3 1 1;  % EL距离, S速度, S风险 -> S, M, S, S, VH, S, M, M
                5 4 0 0 2 0 0 2 3 2 2 5 2 3 3 1 1;  % VL距离, M速度, L风险 -> S, M, S, S, VH, S, M, M
                6 4 0 0 2 0 0 2 3 2 2 5 2 3 3 1 1;  % EL距离, M速度, L风险 -> S, M, S, S, VH, S, M, M
                
                % === 规则组13: 紧急避障场景 ===
                % 近距离 + 快速 + 高遮挡 + 高风险 -> 极高安全权重
                1 5 0 5 5 0 0 2 3 6 6 2 2 4 1 1 1;  % VS距离, F速度, H遮挡, H风险 -> S, M, EH, EH, S, S, H, VL
                1 6 0 5 5 0 0 2 3 6 6 2 2 4 1 1 1;  % VS距离, EF速度, H遮挡, H风险 -> S, M, EH, EH, S, S, H, VL
                2 5 0 5 5 0 0 2 3 6 6 2 2 4 1 1 1;  % S距离, F速度, H遮挡, H风险 -> S, M, EH, EH, S, S, H, VL
                2 6 0 5 5 0 0 2 3 6 6 2 2 4 1 1 1;  % S距离, EF速度, H遮挡, H风险 -> S, M, EH, EH, S, S, H, VL
                1 5 0 6 5 0 0 2 3 6 6 2 2 4 1 1 1;  % VS距离, F速度, VH遮挡, H风险 -> S, M, EH, EH, S, S, H, VL
                1 6 0 6 5 0 0 2 3 6 6 2 2 4 1 1 1;  % VS距离, EF速度, VH遮挡, H风险 -> S, M, EH, EH, S, S, H, VL
                
                % === 规则组14: 精确环航跟踪场景 ===
                % 近距离 + 极慢速度 + 高环航需求 -> 极高环航权重, 极高跟踪权重
                1 1 0 0 0 0 5 6 3 2 2 3 2 2 6 1 1;  % VS距离, ES速度, VH环航需求 -> EH, M, S, S, M, S, S, EH
                2 1 0 0 0 0 5 5 3 2 2 3 2 2 6 1 1;  % S距离, ES速度, VH环航需求 -> VH, M, S, S, M, S, S, EH
                1 2 0 0 0 0 5 6 3 2 2 3 2 2 6 1 1;  % VS距离, VS速度, VH环航需求 -> EH, M, S, S, M, S, S, EH
                2 2 0 0 0 0 5 5 3 2 2 3 2 2 6 1 1;  % S距离, VS速度, VH环航需求 -> VH, M, S, S, M, S, S, EH
                
                % === 规则组15: 复杂环境综合跟踪 ===
                % 中等条件组合 + 中等环航需求 -> 平衡权重策略
                3 4 2 3 3 3 3 4 4 4 4 4 4 4 4 1 1;  % 全中等 -> H, H, H, H, H, H, H, H
                4 3 2 3 3 3 3 3 3 3 3 3 3 3 3 1 1;  % 全中等偏下 -> M, M, M, M, M, M, M, M
                2 5 1 2 2 2 2 4 3 3 3 3 3 5 3 1 1;  % 偏上组合 -> H, M, M, M, M, M, VH, M
                
                % === 规则组16: 极端条件安全模式 ===
                % 极端危险条件 -> 极高安全权重, 极低跟踪和环航权重
                0 0 0 6 6 6 0 1 4 6 6 2 2 2 1 1 1;  % VH遮挡, VH风险, EL误差 -> VL, H, EH, EH, S, S, S, VL
                1 0 0 6 6 6 0 1 4 6 6 2 2 2 1 1 1;  % VS距离, VH遮挡, VH风险, EL误差 -> VL, H, EH, EH, S, S, S, VL
                2 0 0 6 6 6 0 1 4 6 6 2 2 2 1 1 1;  % S距离, VH遮挡, VH风险, EL误差 -> VL, H, EH, EH, S, S, S, VL
                
                % === 规则组17: 优化性能场景 ===
                % 良好条件 + 低环航需求 -> 优化性能权重
                1 4 0 1 1 1 1 5 3 2 2 4 2 5 2 1 1;  % VS距离, M速度, NC遮挡, VS风险, VS误差, VL环航需求 -> VH, M, S, S, H, S, VH, S
                2 4 0 1 1 1 1 4 3 2 2 4 2 5 2 1 1;  % S距离, M速度, NC遮挡, VS风险, VS误差, VL环航需求 -> H, M, S, S, H, S, VH, S
                3 4 0 1 1 1 1 4 3 2 2 4 2 5 2 1 1;  % M距离, M速度, NC遮挡, VS风险, VS误差, VL环航需求 -> H, M, S, S, H, S, VH, S
                
                % === 规则组18: 自适应跟踪策略 ===
                % 根据环航需求自适应调整跟踪策略
                0 0 0 0 0 0 4 4 3 2 2 3 2 2 5 1 1;  % H环航需求 -> H, M, S, S, M, S, S, VH
                0 0 0 0 0 0 5 4 3 2 2 3 2 2 6 1 1;  % VH环航需求 -> H, M, S, S, M, S, S, EH
                0 0 0 0 0 0 1 4 3 2 2 3 2 4 2 1 1;  % VL环航需求 -> H, M, S, S, M, S, H, S
                0 0 0 0 0 0 2 4 3 2 2 3 2 4 2 1 1;  % L环航需求 -> H, M, S, S, M, S, H, S
                
                % === 规则组19: 速度自适应跟踪 ===
                % 根据目标速度自适应调整策略
                0 1 0 0 0 0 0 4 3 2 2 3 2 2 5 1 1;  % ES速度 -> H, M, S, S, M, S, S, VH
                0 2 0 0 0 0 0 4 3 2 2 3 2 2 5 1 1;  % VS速度 -> H, M, S, S, M, S, S, VH
                0 3 0 0 0 0 0 4 3 2 2 3 2 3 4 1 1;  % S速度 -> H, M, S, S, M, S, M, H
                0 4 0 0 0 0 0 4 3 2 2 3 2 4 3 1 1;  % M速度 -> H, M, S, S, M, S, H, M
                0 5 0 0 0 0 0 4 3 2 2 3 2 5 2 1 1;  % F速度 -> H, M, S, S, M, S, VH, S
                0 6 0 0 0 0 0 4 3 2 2 3 2 6 2 1 1;  % EF速度 -> H, M, S, S, M, S, EH, S
                
                % === 规则组20: 距离自适应跟踪 ===
                % 根据目标距离自适应调整策略
                1 0 0 0 0 0 0 5 3 2 2 3 2 3 5 1 1;  % VS距离 -> VH, M, S, S, M, S, M, VH
                2 0 0 0 0 0 0 4 3 2 2 3 2 3 4 1 1;  % S距离 -> H, M, S, S, M, S, M, H
                3 0 0 0 0 0 0 4 3 2 2 3 2 3 4 1 1;  % M距离 -> H, M, S, S, M, S, M, H
                4 0 0 0 0 0 0 3 3 2 2 3 2 3 4 1 1;  % L距离 -> M, M, S, S, M, S, M, H
                5 0 0 0 0 0 0 3 3 2 2 4 2 3 4 1 1;  % VL距离 -> M, M, S, S, H, S, M, H
                6 0 0 0 0 0 0 2 3 2 2 4 2 3 4 1 1;  % EL距离 -> S, M, S, S, H, S, M, H
                ];
            
            obj.fis = addRule(obj.fis, rules);
        end
        
        function adjusted_weights = adjust_weights(obj, UAV, index, tar, OBS, property)
            % 增强版权重调整 - 7输入8输出
            % 输入：
            %   target_dist: 目标距离 (米)
            %   target_speed: 目标速度 (米/秒)
            %   coop_uavs: 协同无人机数量
            %   occlusion_level: 障碍物遮挡程度 (0-1)
            %   collision_risk: 避撞风险 (0-1)
            %   altitude_error: 高度误差 (米)
            %   circular_requirement: 环航需求度 (0-1)
            % 输出：
            %   adjusted_weights: 调整后的权重结构体
            % target_dist, target_speed, coop_uavs, occlusion_level, collision_risk, altitude_error, circular_requirement
            
            % 调整权重 - 主接口函数
            uav=UAV(index);
            current_state=[uav.x,uav.y,uav.z];

            % 1. 计算态势指标
            target_dist = norm(current_state(1:2) - [tar.x, tar.y]);

            [~, ~,~,target_speed] = cal_Acceleration(tar.history_position(end-2:end,:));
            target_speed=target_speed(2);

            coop_uavs = obj.count_cooperative_uavs(uav, UAV);

            occlusion_level = obj.estimate_occlusion(current_state, tar, OBS);

            min_uav_dist = obj.find_min_uav_distance(current_state, UAV, index);
            % 计算碰撞风险（距离越小风险越大）
            collision_risk = max(0, 1 - min(min_uav_dist, uav.APF_distance)/uav.APF_distance); % 假设安全距离10米

            altitude_error = abs(current_state(3) - 150);

            circular_requirement = obj.calculate_circular_requirement(property, target_speed);
            
            % 确保输入在范围内
            target_dist = min(max(target_dist, 0), 200);
            target_speed = min(max(target_speed, 0), 20);
            coop_uavs = min(max(coop_uavs, 0), 3);
            occlusion_level = min(max(occlusion_level, 0), 1);
            collision_risk = min(max(collision_risk, 0), 1);
            altitude_error = min(max(altitude_error, 0), 100);
            circular_requirement = min(max(circular_requirement, 0), 1);
            
            % 模糊推理
            input_vector = [target_dist, target_speed, coop_uavs, occlusion_level, collision_risk, altitude_error, circular_requirement];
            output_weights = evalfis(obj.fis, input_vector);
            
            % 构建调整后的权重结构体
            adjusted_weights = struct();
            adjusted_weights.track = 3.0 * output_weights(1);      % 目标跟踪权重
            adjusted_weights.altitude = 1.5 * output_weights(2);   % 高度保持权重
            adjusted_weights.collision = 2.0 * output_weights(3);  % 碰撞避免权重
            adjusted_weights.vision = 1.0 * output_weights(4);    % 视野障碍权重
            adjusted_weights.energy = 0.5 * output_weights(5);    % 能量效率权重
            adjusted_weights.co_view = 1.0 * output_weights(6);   % 协同视角权重
            adjusted_weights.velocity = 2.0 * output_weights(7);  % 速度一致性权重
            adjusted_weights.circular = 0.5 * output_weights(8);   % 环航跟踪权重
            
            % 调试输出
            % fprintf('扩展版MIMO模糊权重调整 (7输入):\n');
            % fprintf('  输入: 距离=%.1fm, 速度=%.1fm/s, 协同=%d\n', ...
            %     target_dist, target_speed, coop_uavs);
            % fprintf('        遮挡=%.2f, 风险=%.2f, 高度误差=%.1fm, 环航需求=%.2f\n', ...
            %     occlusion_level, collision_risk, altitude_error, circular_requirement);
            % fprintf('  输出权重: 跟踪=%.2f, 高度=%.2f, 碰撞=%.2f, 视野=%.2f\n', ...
            %     adjusted_weights.track, adjusted_weights.altitude, ...
            %     adjusted_weights.collision, adjusted_weights.vision);
            % fprintf('          能量=%.2f, 协同=%.2f, 速度=%.2f, 环航=%.2f\n', ...
            %     adjusted_weights.energy, adjusted_weights.co_view, ...
            %     adjusted_weights.velocity, adjusted_weights.circular);
        end
        
        

        %% 辅助函数：计算环航需求度
        function circular_requirement = calculate_circular_requirement(~, property, target_speed)
            % 计算环航需求度 (0-1)
            % 表示目标速度比无人机最低速度慢的程度，目标越慢，环航需求度越高
            
            % 无人机最低速度
            uav_min_speed = property.uav.vel_lim(1); % 无人机最低速度
            uav_aver_speed= (property.uav.vel_lim(1)+property.uav.vel_lim(2))/2;
            
            if target_speed >= uav_min_speed
                % 目标速度大于等于无人机最低速度，环航需求度较低
                % 线性递减：当目标速度等于无人机最低速度时，需求度为0.5
                % 当目标速度等于最大速度(10m/s)时，需求度为0
                circular_requirement = max(0, 0.5 - (target_speed - uav_min_speed) / (uav_aver_speed - uav_min_speed) * 0.5);
            else
                % 目标速度小于无人机最低速度，环航需求度较高
                % 线性递增：当目标速度等于0时，需求度为1
                % 当目标速度等于无人机最低速度时，需求度为0.5
                circular_requirement = min(1.0, 0.5 + (uav_min_speed - target_speed) / uav_min_speed * 0.5);
            end
            
            % 确保在0-1范围内
            circular_requirement = max(0, min(1.0, circular_requirement));
        end

        function min_dist = find_min_uav_distance(~, current_state, UAV, index)
            % 找到与最近无人机的距离
            min_dist = inf;
            for i = 1:size(UAV, 2)
                if i~=index % 排除自身
                    dist = norm(current_state(1:3) - [UAV(i).x, UAV(i).y, UAV(i).z]);
                    if dist < min_dist
                        min_dist = dist;
                    end
                end
            end
        end
        
        function occlusion = estimate_occlusion(obj, current_state, tar, OBS)
            % 简化版视线遮挡估计
            % 实际应用中应使用更复杂的几何计算
            
            total_obstacles = size(OBS, 2);
            if total_obstacles == 0
                occlusion = 0;
                return;
            end
                        
            % 检查每个障碍物
            occlusion_factor = 0;
            for i = 1:total_obstacles
                % 计算障碍物到视线的距离
                obstacle_pos = [OBS(i).x,OBS(i).x];
                dist_to_line = obj.point_to_line_distance(obstacle_pos, current_state(1:2), [tar.x, tar.y]);
                
                % 如果距离小于障碍物半径，则存在遮挡
                if dist_to_line < OBS(i).r
                    % 计算遮挡程度（简化模型）
                    occlusion_factor = occlusion_factor + ...
                        min(1, OBS(i).r / (dist_to_line + eps));
                end
            end
            
            occlusion = min(1, occlusion_factor);
        end
    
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

        function coop_uavs = count_cooperative_uavs(~, uav, UAV)
            % 计算协同无人机数量
            coop_uavs = 0;
            for i = 1:size(UAV,2)
                if i ~= uav.index && UAV(i).TAR_id == uav.TAR_id && UAV(i).TAR_id ~= 0
                    coop_uavs = coop_uavs + 1;
                end
            end
        end
    end
end

%% 测试函数
function test_extended_mimo_fis()
    % 测试扩展版MIMO模糊系统
    
    fprintf('=== 扩展版无人机路径规划MIMO模糊权重系统测试 (7输入) ===\n\n');
    
    % 创建扩展版MIMO模糊系统
    extended_fis = EnhancedUAVPathWeightFIS();
    
    % 显示系统信息
    fprintf('系统名称: %s\n', extended_fis.fis.Name);
    fprintf('输入数量: %d\n', numel(extended_fis.fis.Inputs));
    fprintf('输出数量: %d\n', numel(extended_fis.fis.Outputs));
    fprintf('规则数量: %d\n', numel(extended_fis.fis.Rules));
    fprintf('\n');
    
    % 测试不同场景
    extended_fis.test_extended_scenarios();
    
    % 性能测试
    fprintf('=== 性能测试 ===\n');
    num_tests = 1000;
    tic;
    for i = 1:num_tests
        % 随机输入测试
        target_dist = rand() * 200;
        target_speed = rand() * 10;
        coop_uavs = rand() * 3;
        occlusion_level = rand();
        collision_risk = rand();
        altitude_error = rand() * 100;
        circular_requirement = rand();
        
        adjusted_weights = extended_fis.adjust_weights(...
            target_dist, target_speed, coop_uavs, occlusion_level, collision_risk, altitude_error, circular_requirement);
    end
    total_time = toc;
    
    fprintf('平均推理时间: %.4f 毫秒\n', (total_time / num_tests) * 1000);
    fprintf('测试完成!\n');
end