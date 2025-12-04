classdef SearchPhaseWeightFIS
    properties
        fis  % 搜索阶段模糊推理系统
    end
    
    methods
        function obj = SearchPhaseWeightFIS()
            % 构造函数 - 创建简化版模糊推理系统
            obj.fis = mamfis('Name', 'SimplifiedSearchPhaseWeightFIS');
            obj = obj.setup_simplified_fis();
        end
        
        function obj = setup_simplified_fis(obj)
            % 设置简化版模糊推理系统（3输入6输出）
            
            %% === 输入变量定义 (3个输入) ===
            
            % 输入1: 高概率区域密度 (0-1)
            % 表示高概率目标存在区域在未搜索区域中的密度
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'high_prob_density');
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trapmf', [0 0 0.1 0.3], 'Name', 'VL'); % 非常低
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trimf', [0.2 0.4 0.5], 'Name', 'L');   % 低
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trimf', [0.4 0.6 0.7], 'Name', 'M');   % 中等
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trimf', [0.6 0.8 0.9], 'Name', 'H');   % 高
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trapmf', [0.8 0.9 1 1], 'Name', 'VH'); % 非常高
            
            % 输入2: 协同无人机数量 (0-3)
            obj.fis = addInput(obj.fis, [0, 3], 'Name', 'cooperative_uavs');
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [0 0 0.5 1.5], 'Name', 'N'); % 无
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trimf', [1 1.5 2.5], 'Name', 'F');     % 少
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [2 3 3 3], 'Name', 'M');     % 多
            
            % 输入3: 搜索时间压力 (0-1)
            % 表示剩余搜索时间与总搜索时间的比例，值越小表示时间压力越大
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'time_pressure');
            obj.fis = addMF(obj.fis, 'time_pressure', 'trapmf', [0 0 0.1 0.3], 'Name', 'VH'); % 非常高压力
            obj.fis = addMF(obj.fis, 'time_pressure', 'trimf', [0.2 0.4 0.5], 'Name', 'H');   % 高压力
            obj.fis = addMF(obj.fis, 'time_pressure', 'trimf', [0.4 0.6 0.7], 'Name', 'M');   % 中等压力
            obj.fis = addMF(obj.fis, 'time_pressure', 'trimf', [0.6 0.8 0.9], 'Name', 'L');   % 低压力
            obj.fis = addMF(obj.fis, 'time_pressure', 'trapmf', [0.8 0.9 1 1], 'Name', 'VL'); % 非常低压力
            
            %% === 输出变量定义 (6个输出) ===
            
            % 输出1: JA1权重调整因子 (0-2)
            % 对应高概率区域覆盖权重
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_JA1');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % 输出2: JA2权重调整因子 (0-2)
            % 对应未知区域探索权重
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_JA2');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % 输出3: JC权重调整因子 (0-2)
            % 对应碰撞避免权重
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_JC');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % 输出4: J5权重调整因子 (0-2)
            % 对应协同搜索权重（促进通信距离内协同）
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_J5');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % 输出5: J6权重调整因子 (0-2)
            % 对应视场重叠抑制权重
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_J6');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % 输出6: JD权重调整因子 (0-2)
            % 对应高度保持权重
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_JD');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            %% === 简化版模糊规则库 (3输入6输出) ===
            % 规则格式: [输入1, 输入2, 输入3, 输出1, 输出2, 输出3, 输出4, 输出5, 输出6, 权重, 连接符]
            
            rules = [
                % === 规则组1: 高概率区域搜索 ===
                % 高概率密度 -> 高JA1权重，低JA2权重
                4 0 0 5 2 3 3 3 3 1 1;  % H概率密度 -> VH, S, M, M, M, M
                5 0 0 5 2 3 3 3 3 1 1;  % VH概率密度 -> VH, S, M, M, M, M
                4 1 0 5 2 3 3 3 3 1 1;  % H概率密度, 无协同 -> VH, S, M, M, M, M
                5 1 0 5 2 3 3 3 3 1 1;  % VH概率密度, 无协同 -> VH, S, M, M, M, M
                
                % === 规则组2: 多机协同搜索 ===
                % 多无人机 -> 高协同权重，高重叠抑制权重
                0 3 0 3 3 3 4 4 3 1 1;  % M协同 -> M, M, M, H, H, M
                0 2 0 3 3 3 4 4 3 1 1;  % F协同 -> M, M, M, H, H, M
                3 3 0 3 3 3 4 4 3 1 1;  % M概率密度, M协同 -> M, M, M, H, H, M
                3 2 0 3 3 3 4 4 3 1 1;  % M概率密度, F协同 -> M, M, M, H, H, M
                
                % === 规则组3: 时间压力搜索 ===
                % 高时间压力 -> 高JA1权重，高JA2权重，低安全权重
                0 0 1 5 5 2 3 3 3 1 1;  % VH时间压力 -> VH, VH, S, M, M, M
                0 0 2 5 5 2 3 3 3 1 1;  % H时间压力 -> VH, VH, S, M, M, M
                0 1 1 5 5 2 3 3 3 1 1;  % 无协同, VH时间压力 -> VH, VH, S, M, M, M
                0 1 2 5 5 2 3 3 3 1 1;  % 无协同, H时间压力 -> VH, VH, S, M, M, M
                
                % === 规则组4: 低概率密度探索 ===
                % 低概率密度 -> 高JA2权重，低JA1权重
                1 0 0 2 5 3 3 3 3 1 1;  % VL概率密度 -> S, VH, M, M, M, M
                2 0 0 2 5 3 3 3 3 1 1;  % L概率密度 -> S, VH, M, M, M, M
                1 1 0 2 5 3 3 3 3 1 1;  % VL概率密度, 无协同 -> S, VH, M, M, M, M
                2 1 0 2 5 3 3 3 3 1 1;  % L概率密度, 无协同 -> S, VH, M, M, M, M
                
                % === 规则组5: 多机高概率搜索 ===
                % 多无人机 + 高概率密度 -> 高JA1权重，高协同权重
                4 3 0 5 3 3 4 4 3 1 1;  % H概率密度, M协同 -> VH, M, M, H, H, M
                5 3 0 5 3 3 4 4 3 1 1;  % VH概率密度, M协同 -> VH, M, M, H, H, M
                4 2 0 5 3 3 4 4 3 1 1;  % H概率密度, F协同 -> VH, M, M, H, H, M
                5 2 0 5 3 3 4 4 3 1 1;  % VH概率密度, F协同 -> VH, M, M, H, H, M
                
                % === 规则组6: 高时间压力高概率 ===
                % 高时间压力 + 高概率密度 -> 极高JA1权重，低JA2权重
                4 0 1 5 1 3 3 3 3 1 1;  % H概率密度, VH时间压力 -> EH, VL, M, M, M, M
                5 0 1 5 1 3 3 3 3 1 1;  % VH概率密度, VH时间压力 -> EH, VL, M, M, M, M
                4 0 2 5 1 3 3 3 3 1 1;  % H概率密度, H时间压力 -> VH, VL, M, M, M, M
                5 0 2 5 1 3 3 3 3 1 1;  % VH概率密度, H时间压力 -> VH, VL, M, M, M, M
                
                % === 规则组7: 单机搜索策略 ===
                % 无协同无人机 -> 低协同权重，中等搜索权重
                0 1 0 3 3 3 2 2 3 1 1;  % N协同 -> M, M, M, S, S, M
                3 1 0 3 3 3 2 2 3 1 1;  % M概率密度, N协同 -> M, M, M, S, S, M
                4 1 0 3 3 3 2 2 3 1 1;  % H概率密度, N协同 -> M, M, M, S, S, M
                
                % === 规则组8: 平衡搜索策略 ===
                % 中等条件组合 -> 平衡权重
                3 2 3 3 3 3 3 3 3 1 1;  % 全中等 -> M, M, M, M, M, M
                3 1 3 3 3 3 3 3 3 1 1;  % 中等概率密度, 无协同 -> M, M, M, M, M, M
                
                % === 规则组9: 低时间压力探索 ===
                % 低时间压力 + 低概率密度 -> 高JA2权重，低JA1权重
                1 0 4 2 5 3 3 3 3 1 1;  % VL概率密度, L时间压力 -> S, VH, M, M, M, M
                2 0 4 2 5 3 3 3 3 1 1;  % L概率密度, L时间压力 -> S, VH, M, M, M, M
                1 0 5 2 5 3 3 3 3 1 1;  % VL概率密度, VL时间压力 -> S, VH, M, M, M, M
                2 0 5 2 5 3 3 3 3 1 1;  % L概率密度, VL时间压力 -> S, VH, M, M, M, M
                
                % === 规则组10: 紧急搜索模式 ===
                % 高时间压力 + 多无人机 -> 高搜索权重，高协同权重
                0 3 1 5 5 2 4 4 2 1 1;  % M协同, VH时间压力 -> VH, VH, S, H, H, S
                0 2 1 5 5 2 4 4 2 1 1;  % F协同, VH时间压力 -> VH, VH, S, H, H, S
                0 3 2 5 5 2 4 4 2 1 1;  % M协同, H时间压力 -> VH, VH, S, H, H, S
                0 2 2 5 5 2 4 4 2 1 1;  % F协同, H时间压力 -> VH, VH, S, H, H, S
                ];
            
            obj.fis = addRule(obj.fis, rules);
        end
        
        function adjusted_weights = adjust_weights(obj, uav, UAV, i, time)
            % 搜索阶段权重调整
            % 输入：
            %   high_prob_density: 高概率区域密度 (0-1)
            %   cooperative_uavs: 协同无人机数量
            %   time_pressure: 时间压力 (0-1)
            % 输出：
            %   adjusted_weights: 调整后的权重结构体

            high_prob_density = calculate_high_prob_density_simplified(uav);
            time_pressure = calculate_time_pressure_simplified(time);
            cooperative_uavs = count_cooperative_uavs_simplified(i, UAV);

            % 确保输入在范围内
            high_prob_density = min(max(high_prob_density, 0), 1);
            cooperative_uavs = min(max(cooperative_uavs, 0), 3);
            time_pressure = min(max(time_pressure, 0), 1);
            
            % 模糊推理
            input_vector = [high_prob_density, cooperative_uavs, time_pressure];
            output_weights = evalfis(obj.fis, input_vector);
            
            % 构建调整后的权重结构体
            adjusted_weights = struct();
            adjusted_weights.w_JA1 = 8.0 * output_weights(1);  % JA1权重调整
            adjusted_weights.w_JA2 = 1.0 * output_weights(2);  % JA2权重调整
            adjusted_weights.w_JC = 4.0 * output_weights(3);   % JC权重调整
            adjusted_weights.w_J5 = 1.0 * output_weights(4);   % J5权重调整
            adjusted_weights.w_J6 = 1.0 * output_weights(5);   % J6权重调整
            adjusted_weights.w_JD = 1.0 * output_weights(6);   % JD权重调整
            
            % 调试输出
            % fprintf('搜索阶段模糊权重调整:\n');
            % fprintf('  输入: 高概率密度=%.2f, 协同=%d, 时间压力=%.2f\n', ...
            %     high_prob_density, cooperative_uavs, time_pressure);
            % fprintf('  输出权重: JA1=%.2f, JA2=%.2f, JC=%.2f, J5=%.2f, J6=%.2f, JD=%.2f\n', ...
            %     adjusted_weights.w_JA1, adjusted_weights.w_JA2, adjusted_weights.w_JC, ...
            %     adjusted_weights.w_J5, adjusted_weights.w_J6, adjusted_weights.w_JD);
        end
                     
        function plot_simplified_analysis(obj)
            % 绘制简化版系统分析图表
            
            fprintf('生成简化版搜索阶段模糊系统分析图表...\n');
            
            figure('Position', [100, 100, 1200, 800]);
            
            % 1. 高概率密度对权重的影响
            subplot(2, 2, 1);
            obj.plot_prob_density_impact();
            title('高概率密度对权重的影响');
            
            % 2. 时间压力对权重的影响
            subplot(2, 2, 2);
            obj.plot_time_pressure_impact();
            title('时间压力对权重的影响');
            
            % 3. 协同无人机数量对权重的影响
            subplot(2, 2, 3);
            obj.plot_cooperative_impact();
            title('协同无人机数量对权重的影响');
            
            % 4. 综合场景分析
            subplot(2, 2, 4);
            obj.plot_comprehensive_simplified_scenarios();
            title('综合搜索场景权重分析');
            
            sgtitle('简化版搜索阶段无人机路径规划模糊权重系统分析', 'FontSize', 16, 'FontWeight', 'bold');
        end
        
        function plot_prob_density_impact(obj)
            % 绘制高概率密度对权重的影响
            
            % 固定其他输入为典型值
            fixed_inputs = [0.5, 1.5, 0.5];
            
            % 变化高概率密度
            densities = linspace(0, 1, 20);
            weights_JA1 = zeros(size(densities));
            weights_JA2 = zeros(size(densities));
            weights_JC = zeros(size(densities));
            weights_JD = zeros(size(densities));
            
            for i = 1:length(densities)
                input_vector = fixed_inputs;
                input_vector(1) = densities(i);
                
                output_weights = evalfis(obj.fis, input_vector);
                weights_JA1(i) = output_weights(1);
                weights_JA2(i) = output_weights(2);
                weights_JC(i) = output_weights(3);
                weights_JD(i) = output_weights(6);
            end
            
            plot(densities, weights_JA1, 'r-', 'LineWidth', 2); hold on;
            plot(densities, weights_JA2, 'g-', 'LineWidth', 2);
            plot(densities, weights_JC, 'b-', 'LineWidth', 2);
            plot(densities, weights_JD, 'm-', 'LineWidth', 2);
            
            xlabel('高概率区域密度');
            ylabel('权重调整因子');
            legend({'JA1权重', 'JA2权重', 'JC权重', 'JD权重'}, 'Location', 'best');
            grid on;
        end
        
        function plot_time_pressure_impact(obj)
            % 绘制时间压力对权重的影响
            
            % 固定其他输入为典型值
            fixed_inputs = [0.5, 1.5, 0.5];
            
            % 变化时间压力
            pressures = linspace(0, 1, 20);
            weights_JA1 = zeros(size(pressures));
            weights_JA2 = zeros(size(pressures));
            weights_JC = zeros(size(pressures));
            weights_JD = zeros(size(pressures));
            
            for i = 1:length(pressures)
                input_vector = fixed_inputs;
                input_vector(3) = pressures(i);
                
                output_weights = evalfis(obj.fis, input_vector);
                weights_JA1(i) = output_weights(1);
                weights_JA2(i) = output_weights(2);
                weights_JC(i) = output_weights(3);
                weights_JD(i) = output_weights(6);
            end
            
            plot(pressures, weights_JA1, 'r-', 'LineWidth', 2); hold on;
            plot(pressures, weights_JA2, 'g-', 'LineWidth', 2);
            plot(pressures, weights_JC, 'b-', 'LineWidth', 2);
            plot(pressures, weights_JD, 'm-', 'LineWidth', 2);
            
            xlabel('时间压力');
            ylabel('权重调整因子');
            legend({'JA1权重', 'JA2权重', 'JC权重', 'JD权重'}, 'Location', 'best');
            grid on;
        end
        
        function plot_cooperative_impact(obj)
            % 绘制协同无人机数量对权重的影响
            
            % 固定其他输入为典型值
            fixed_inputs = [0.5, 1.5, 0.5];
            
            % 变化协同无人机数量
            uavs = linspace(0, 3, 20);
            weights_J5 = zeros(size(uavs));
            weights_J6 = zeros(size(uavs));
            weights_JA1 = zeros(size(uavs));
            weights_JC = zeros(size(uavs));
            
            for i = 1:length(uavs)
                input_vector = fixed_inputs;
                input_vector(2) = uavs(i);
                
                output_weights = evalfis(obj.fis, input_vector);
                weights_J5(i) = output_weights(4);
                weights_J6(i) = output_weights(5);
                weights_JA1(i) = output_weights(1);
                weights_JC(i) = output_weights(3);
            end
            
            plot(uavs, weights_J5, 'r-', 'LineWidth', 2); hold on;
            plot(uavs, weights_J6, 'g-', 'LineWidth', 2);
            plot(uavs, weights_JA1, 'b-', 'LineWidth', 2);
            plot(uavs, weights_JC, 'm-', 'LineWidth', 2);
            
            xlabel('协同无人机数量');
            ylabel('权重调整因子');
            legend({'J5权重', 'J6权重', 'JA1权重', 'JC权重'}, 'Location', 'best');
            grid on;
        end
        
        function plot_comprehensive_simplified_scenarios(obj)
            % 绘制综合简化版场景分析
            
            % 定义测试场景
            scenarios = {
                '高概率搜索', [0.8, 2, 0.4];
                '多机协同', [0.4, 3, 0.5];
                '时间压力', [0.3, 1, 0.9];
                '低概率探索', [0.2, 1, 0.3];
                '平衡策略', [0.5, 2, 0.6];
                '紧急模式', [0.6, 3, 0.9];
            };
            
            num_scenarios = size(scenarios, 1);
            weights_matrix = zeros(num_scenarios, 6);
            scenario_names = scenarios(:, 1);
            
            for i = 1:num_scenarios
                input_vector = scenarios{i, 2};
                output_weights = evalfis(obj.fis, input_vector);
                weights_matrix(i, :) = output_weights;
            end
            
            % 绘制堆叠条形图
            bar(weights_matrix, 'stacked');
            set(gca, 'XTickLabel', scenario_names, 'XTickLabelRotation', 45);
            ylabel('权重调整因子');
            legend({'JA1', 'JA2', 'JC', 'J5', 'J6', 'JD'}, 'Location', 'best');
            grid on;
        end
    end
end

%% 辅助函数：计算简化版输入变量
function high_prob_density = calculate_high_prob_density_simplified(uav)
    % 计算高概率区域密度 (0-1)
    % 高概率目标存在区域的密度,先高后低

    prob_threshold = 0.2; % 默认高概率阈值
    
    % 计算高概率区域比例
    high_prob_cells = uav.proba(uav.proba>prob_threshold);
    high_prob_density = min(1.0, numel(high_prob_cells) / numel(uav.proba));
end
    
function time_pressure = calculate_time_pressure_simplified(time)
    % 计算时间压力 (0-1)
    % 值越小表示时间压力越大
        
    time_ratio = time.step / time.step_max;
    % 时间压力：剩余时间比例，值越小压力越大
    time_pressure = max(0, min(1.0, 1.0 - time_ratio));
end

function cooperative_uavs = count_cooperative_uavs_simplified(i, UAV)
    % 计算协同搜索的无人机数量

    [~,uav_num]=size(UAV);
    cooperative_uavs=0;

    %无人机在通信范围内，而且在搜索阶段
    for n=1:uav_num
        if n==i
            continue;                                           % n=i repersents self
        end
        d=sqrt((UAV(i).x-UAV(n).x)^2+(UAV(i).y-UAV(n).y)^2);    % Calculate the distance between UAVs
    
        %% Information transmission begins when the distance between UAVs is less than the communication range
        if d<UAV(n).com_distance && UAV(n).TAR_id==0
            cooperative_uavs=cooperative_uavs+1;
        end
    end
end