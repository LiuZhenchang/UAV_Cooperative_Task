classdef GimbalWeightFIS
    properties
        fis
    end
    
    methods
        function obj = GimbalWeightFIS()
            % 构造函数 - 创建模糊推理系统
            obj.fis = mamfis('Name', 'GimbalWeightAdjustment');
            obj = obj.setup_inputs();
            obj = obj.setup_outputs();
            obj = obj.setup_rules();
        end
        
        function obj = setup_inputs(obj)
            % === 输入1: 目标接近度 (0-200米) ===
            obj.fis = addInput(obj.fis, [0, 200], 'Name', 'target_proximity');
            obj.fis = addMF(obj.fis, 'target_proximity', 'trapmf', [0 0 20 60], 'Name', 'VS'); % 非常近
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [40 80 120], 'Name', 'S');  % 近
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [100 140 180], 'Name', 'M'); % 中等
            obj.fis = addMF(obj.fis, 'target_proximity', 'trapmf', [160 180 200 200], 'Name', 'L'); % 远
            
            % === 输入2: 目标速度 (0-10米/秒) ===
            obj.fis = addInput(obj.fis, [0, 10], 'Name', 'target_speed');
            obj.fis = addMF(obj.fis, 'target_speed', 'trapmf', [0 0 2 2.5], 'Name', 'VS'); % 非常慢
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [2 4 5.5], 'Name', 'S');  % 慢
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [5 6.5 8], 'Name', 'M'); % 中等
            obj.fis = addMF(obj.fis, 'target_speed', 'trapmf', [7 9 10 10], 'Name', 'F'); % 快
            
            % === 输入3: 协同无人机数量 (0-3) ===
            obj.fis = addInput(obj.fis, [0, 3], 'Name', 'cooperative_uavs');
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [0 0 0.5 1.5], 'Name', 'N'); % 无
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trimf', [1 1.5 2.5], 'Name', 'F'); % 少
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [2 3 3 3], 'Name', 'M'); % 多
            
            % === 输入4: 目标存在概率质量 (0-1) ===
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'prob_mass');
            obj.fis = addMF(obj.fis, 'prob_mass', 'trapmf', [0 0 0.1 0.4], 'Name', 'L'); % 低
            obj.fis = addMF(obj.fis, 'prob_mass', 'trimf', [0.3 0.5 0.8], 'Name', 'M'); % 中
            obj.fis = addMF(obj.fis, 'prob_mass', 'trapmf', [0.7 0.9 1 1], 'Name', 'H'); % 高
        end
        
        function obj = setup_outputs(obj)
            % === 输出1: 目标在视野中的权重 (0-2.0) ===
            obj.fis = addOutput(obj.fis, [0, 2.0], 'Name', 'w_target');
            obj.fis = addMF(obj.fis, 'w_target', 'trapmf', [0 0.1 0.3 0.6], 'Name', 'VL'); % 非常低
            obj.fis = addMF(obj.fis, 'w_target', 'trimf', [0.4 0.7 1.0], 'Name', 'L'); % 低
            obj.fis = addMF(obj.fis, 'w_target', 'trimf', [0.8 1.2 1.5], 'Name', 'M'); % 中等
            obj.fis = addMF(obj.fis, 'w_target', 'trapmf', [1.3 1.7 2.0 2.0], 'Name', 'H'); % 高
            
            % === 输出2: 高概率区域覆盖权重 (0-2.0) ===
            obj.fis = addOutput(obj.fis, [0, 2.0], 'Name', 'w_prob');
            obj.fis = addMF(obj.fis, 'w_prob', 'trapmf', [0 0.1 0.3 0.6], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'w_prob', 'trimf', [0.4 0.7 1.0], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'w_prob', 'trimf', [0.8 1.2 1.5], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'w_prob', 'trapmf', [1.3 1.7 2.0 2.0], 'Name', 'H');
            
            % === 输出3: 视野重叠惩罚权重 (0-2.0) ===
            obj.fis = addOutput(obj.fis, [0, 2.0], 'Name', 'w_overlap');
            obj.fis = addMF(obj.fis, 'w_overlap', 'trapmf', [0 0.1 0.3 0.6], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'w_overlap', 'trimf', [0.4 0.7 1.0], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'w_overlap', 'trimf', [0.8 1.2 1.5], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'w_overlap', 'trapmf', [1.3 1.7 2.0 2.0], 'Name', 'H');
        end
        
        function obj = setup_rules(obj)
            % 规则库 - 基于专家知识
            rules = [
                        % 规则1: 目标近且慢 - 高精度跟踪
                        1 1 0 0 4 3 2 1 1;
                        1 2 0 0 4 3 2 1 1;
                        
                        % 规则2: 目标远但慢 - 中等跟踪，注重高概率区域
                        4 1 0 0 3 4 3 1 1;
                        4 2 0 0 3 4 3 1 1;
                        2 1 0 0 3 4 3 1 1;
                        2 2 0 0 3 4 3 1 1;
                        3 1 0 0 3 4 3 1 1;
                        3 2 0 0 3 4 3 1 1;

                        % 规则3: 目标近且快 - 高精度跟踪，允许忽略高概率区域
                        1 4 0 0 4 2 3 1 1;
                        1 3 0 0 4 2 3 1 1;
                        
                        % 规则4: 目标远且快 - 中等跟踪，注重减少重叠
                        4 4 0 0 3 3 4 1 1;
                        4 3 0 0 3 3 4 1 1;
                        2 4 0 0 3 3 4 1 1;
                        2 3 0 0 3 3 4 1 1;
                        3 4 0 0 3 3 4 1 1;
                        3 3 0 0 3 3 4 1 1;
                        
                        % 规则5: 高目标存在概率质量 - 注重覆盖高概率区域
                        0 0 0 3 3 4 3 1 1;
                        
                        % 规则6: 低目标存在概率质量 - 降低高概率区域权重
                        0 0 0 1 3 2 3 1 1;
                        
                        % 规则7: 多协同无人机 - 注重减少重叠
                        0 0 3 0 3 3 4 1 1;
                        0 0 2 0 3 3 4 1 1;
                                               
                        % 规则8: 无协同无人机 - 忽略重叠惩罚
                        0 0 1 0 3 3 1 1 1;
                        
                        % 规则9: 平衡策略
                        3 3 2 2 3 3 3 1 1;
                    ];
            
            obj.fis = addRule(obj.fis, rules);
        end
        
        function [w_target, w_prob, w_overlap] = adjust_weights(obj, target_dist, target_speed, coop_uavs, prob_mass)
            % 调整权重
            % 输入：
            %   target_dist: 目标距离 (米)
            %   target_speed: 目标速度 (米/秒)
            %   coop_uavs: 协同无人机数量
            %   prob_mass: 目标存在概率质量 (0-1)
            % 输出：
            %   w_target: 目标在视野中的权重
            %   w_prob: 高概率区域覆盖权重
            %   w_overlap: 视野重叠惩罚权重
            
            % 确保输入在范围内
            target_dist = min(max(target_dist, 0), 200);
            target_speed = min(max(target_speed, 0), 10);
            coop_uavs = min(max(coop_uavs, 0), 3);
            prob_mass = min(max(prob_mass, 0), 1);
            
            % 模糊推理
            weights = evalfis(obj.fis, [target_dist, target_speed, coop_uavs, prob_mass]);
            
            % 输出权重
            w_target = 3*weights(1);
            w_prob = 1*weights(2);
            w_overlap = 1*weights(3);
            
            % 调试输出
            % fprintf('权重调整: 距离=%.1fm, 速度=%.1fm/s, 协同=%d, 概率质量=%.2f\n', ...
            %     target_dist, target_speed, coop_uavs, prob_mass);
            % fprintf('输出: 目标权重=%.2f, 概率权重=%.2f, 重叠权重=%.2f\n', w_target, w_prob, w_overlap);
        end
    end
end