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

            % === 输入5: 跟踪质量指标 (0-1) ===
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'tracking_quality');
            obj.fis = addMF(obj.fis, 'tracking_quality', 'trapmf', [0 0 0.2 0.4], 'Name', 'Poor');
            obj.fis = addMF(obj.fis, 'tracking_quality', 'trimf', [0.3 0.5 0.7], 'Name', 'Fair');
            obj.fis = addMF(obj.fis, 'tracking_quality', 'trapmf', [0.6 0.8 1 1], 'Name', 'Good');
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

            % === 输出4: 平滑性权重 (0-2.0) ===
            obj.fis = addOutput(obj.fis, [0, 2.0], 'Name', 'w_smooth');
            obj.fis = addMF(obj.fis, 'w_smooth', 'trapmf', [0 0.1 0.3 0.6], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'w_smooth', 'trimf', [0.4 0.7 1.0], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'w_smooth', 'trimf', [0.8 1.2 1.5], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'w_smooth', 'trapmf', [1.3 1.7 2.0 2.0], 'Name', 'H');
        end
        
        function obj = setup_rules(obj)
            % 规则库 - 基于专家知识
            rules = [
                        % === 规则组1: 高质量精确跟踪 ===
                        % 近距离 + 慢速 + 高跟踪质量 -> 高目标权重，中等平滑性
                        1 1 0 0 3 4 3 2 3 1 1;  % VS, VS, Good -> H, M, L, M
                        1 2 0 0 3 4 3 2 3 1 1;  % VS, S, Good -> H, M, L, M
                        2 1 0 0 3 4 3 2 3 1 1;  % S, VS, Good -> H, M, L, M
                        2 2 0 0 3 4 3 2 3 1 1;  % S, S, Good -> H, M, L, M
                        
                        % === 规则组2: 高速目标跟踪 ===
                        % 近距离 + 快速 -> 高目标权重，高平滑性（防抖动）
                        1 4 0 0 0 4 2 3 4 1 1;  % VS, F -> H, L, M, H
                        1 3 0 0 0 4 2 3 4 1 1;  % VS, M -> H, L, M, H
                        2 4 0 0 0 4 2 3 4 1 1;  % S, F -> H, L, M, H
                        2 3 0 0 0 4 2 3 4 1 1;  % S, M -> H, L, M, H
                        
                        % === 规则组3: 高概率区域搜索 ===
                        % 远距离 + 高概率质量 -> 高概率权重，中等平滑性
                        4 0 0 3 0 3 4 3 3 1 1;  % L, H -> M, H, M, M
                        3 0 0 3 0 3 4 3 3 1 1;  % M, H -> M, H, M, M
                        4 1 0 3 0 3 4 3 3 1 1;  % L, VS, H -> M, H, M, M
                        4 2 0 3 0 3 4 3 3 1 1;  % L, S, H -> M, H, M, M
                        
                        % === 规则组4: 多机协同优化 ===
                        % 多无人机 + 中等跟踪质量 -> 高重叠惩罚，高平滑性
                        0 0 3 0 2 3 3 4 4 1 1;  % M, Fair -> M, M, H, H
                        0 0 2 0 2 3 3 4 4 1 1;  % F, Fair -> M, M, H, H
                        0 0 3 0 3 3 3 4 4 1 1;  % M, Good -> M, M, H, H
                        
                        % === 规则组5: 跟踪质量驱动策略 ===
                        % 差跟踪质量 -> 增加目标权重，降低平滑性（允许快速调整）
                        0 0 0 0 1 4 3 3 2 1 1;  % Poor -> H, M, M, L
                        
                        % 好跟踪质量 -> 维持权重，中等平滑性
                        0 0 0 0 3 3 3 3 3 1 1;  % Good -> M, M, M, M
                        
                        % === 规则组6: 概率质量驱动策略 ===
                        % 高概率质量 -> 增加概率权重，中等平滑性
                        0 0 0 3 0 3 4 3 3 1 1;  % H -> M, H, M, M
                        
                        % 低概率质量 -> 降低概率权重，低平滑性（快速搜索）
                        0 0 0 1 0 3 2 3 2 1 1;  % L -> M, L, M, L
                        
                        % === 规则组7: 协同数量驱动策略 ===
                        % 多协同无人机 -> 增加重叠惩罚，高平滑性
                        0 0 3 0 0 3 3 4 4 1 1;  % M -> M, M, H, H
                        0 0 2 0 0 3 3 4 4 1 1;  % F -> M, M, H, H
                        
                        % 无协同无人机 -> 降低重叠惩罚，低平滑性
                        0 0 1 0 0 3 3 1 2 1 1;  % N -> M, M, VL, L
                        
                        % === 规则组8: 综合平衡策略 ===
                        % 中等条件组合 -> 平衡权重
                        3 3 2 2 2 3 3 3 3 1 1;  % 全中等 -> M, M, M, M
                        
                        % === 规则组9: 远距离低速跟踪 ===
                        % 远距离 + 低速 -> 中等目标权重，高概率权重
                        4 1 0 0 0 3 4 3 3 1 1;  % L, VS -> M, H, M, M
                        4 2 0 0 0 3 4 3 3 1 1;  % L, S -> M, H, M, M
                        3 1 0 0 0 3 4 3 3 1 1;  % M, VS -> M, H, M, M
                        3 2 0 0 0 3 4 3 3 1 1;  % M, S -> M, H, M, M
                        
                        % === 规则组10: 近距离高概率跟踪 ===
                        % 近距离 + 高概率 -> 高目标权重，高概率权重
                        1 0 0 3 0 4 4 2 3 1 1;  % VS, H -> H, H, L, M
                        2 0 0 3 0 4 4 2 3 1 1;  % S, H -> H, H, L, M
                        
                        % === 规则组11: 差跟踪质量恢复 ===
                        % 差跟踪质量 + 中等距离 -> 高目标权重，低平滑性
                        3 0 0 0 1 4 3 3 2 1 1;  % M, Poor -> H, M, M, L
                        4 0 0 0 1 4 3 3 2 1 1;  % L, Poor -> H, M, M, L
                        
                        % === 规则组12: 高速多机协同 ===
                        % 高速 + 多无人机 -> 中等目标权重，高重叠惩罚，高平滑性
                        0 4 3 0 0 3 3 4 4 1 1;  % F, M -> M, M, H, H
                        0 3 3 0 0 3 3 4 4 1 1;  % M, M -> M, M, H, H
                        
                        % === 规则组13: 低概率多机搜索 ===
                        % 低概率 + 多无人机 -> 中等概率权重，高重叠惩罚
                        0 0 3 1 0 3 3 4 3 1 1;  % M, L -> M, M, H, M
                        
                        % === 规则组14: 高质量协同跟踪 ===
                        % 好跟踪质量 + 多无人机 -> 平衡权重，高平滑性
                        0 0 3 0 3 3 3 3 4 1 1;  % M, Good -> M, M, M, H
                    ];
            
            obj.fis = addRule(obj.fis, rules);
        end
        
        function [w_target, w_prob, w_overlap, w_smooth] = adjust_weights(obj, target_dist, target_speed, coop_uavs, prob_mass, tracking_quality)
            % 调整权重
            % 输入：
            %   target_dist: 目标距离 (米)
            %   target_speed: 目标速度 (米/秒)
            %   coop_uavs: 协同无人机数量
            %   prob_mass: 目标存在概率质量 (0-1)
            %   tracking_quality: 跟踪质量指标 (0-1)
            % 输出：
            %   w_target: 目标在视野中的权重
            %   w_prob: 高概率区域覆盖权重
            %   w_overlap: 视野重叠惩罚权重
            %   w_smooth: 运动平滑性权重
            
            % 确保输入在范围内
            target_dist = min(max(target_dist, 0), 200);
            target_speed = min(max(target_speed, 0), 10);
            coop_uavs = min(max(coop_uavs, 0), 3);
            prob_mass = min(max(prob_mass, 0), 1);
            tracking_quality = min(max(tracking_quality, 0), 1);
            
            % 模糊推理
            weights = evalfis(obj.fis, [target_dist, target_speed, coop_uavs, prob_mass, tracking_quality]);
            
            % 输出权重
            w_target = 3*weights(1);
            w_prob = 1.5*weights(2);
            w_overlap = 1*weights(3);
            w_smooth = 1.0 * weights(4);
            
            % 调试输出
            % fprintf('简化版权重调整:\n');
            % fprintf('  输入: 距离=%.1fm, 速度=%.1fm/s, 协同=%d, 概率质量=%.4f, 跟踪质量=%.2f\n', ...
            %     target_dist, target_speed, coop_uavs, prob_mass, tracking_quality);
            % fprintf('  输出: 目标权重=%.2f, 概率权重=%.2f, 重叠权重=%.2f, 平滑权重=%.2f\n', ...
            %     w_target, w_prob, w_overlap, w_smooth);
        end
    end
end