function result = divideTaskAreaForUAVRelay(area, maxCommTime, uavNum, commRadius, cruiseSpeed, minTurnRadius, trajType, varargin)
    % 固定翼通信中继区域划分函数（圆形/8字型轨迹+转弯半径约束）
    % 输入参数：
    %   area           - 任务区域总面积（m²），必须>0
    %   maxCommTime    - 最大允许通信时间（s），必须>0
    %   uavNum         - 固定翼数量（架），必须≥1
    %   commRadius     - 通信半径（m），必须>0
    %   cruiseSpeed    - 巡航速度（m/s），必须>0
    %   minTurnRadius  - 最小转弯半径（m），必须>0（硬约束）
    %   trajType       - 轨迹类型：'circle'（圆形）/'figure8'（8字型）
    %   varargin       - 可选参数：aspect_ratio（母区域长宽比，默认1.0）
    % 输出参数：
    %   result         - 结构体，包含区域参数、子区域详情、验证结果和优化建议

    % -------------------------- 1. 参数处理与校验 --------------------------
    % 解析可选参数（长宽比）
    if nargin < 8
        aspectRatio = 1.0;
    else
        aspectRatio = varargin{1};
        if ~(aspectRatio > 0)
            result.status = 'error';
            result.errorInfo = '长宽比必须大于0';
            result.parentArea = [];
            result.subAreas = [];
            result.validation = [];
            result.optimization = [];
            return;
        end
    end

    % 新增参数校验
    validateParams = {
        area > 0, '任务区域面积必须大于0';
        maxCommTime > 0, '最大通信时间必须大于0';
        uavNum >= 1, '固定翼数量必须≥1';
        commRadius > 0, '通信半径必须大于0';
        cruiseSpeed > 0, '巡航速度必须大于0';
        minTurnRadius > 0, '最小转弯半径必须大于0';
        strcmp(trajType, 'circle') || strcmp(trajType, 'figure8'), '轨迹类型仅支持''circle''或''figure8'''
    };

    errorInfo = '';
    for i = 1:size(validateParams, 1)
        if ~validateParams{i, 1}
            errorInfo = [errorInfo validateParams{i, 2} '；'];
        end
    end
    if ~isempty(errorInfo)
        result.status = 'error';
        result.errorInfo = errorInfo(1:end-1);
        result.parentArea = [];
        result.subAreas = [];
        result.validation = [];
        result.optimization = [];
        return;
    end

    % -------------------------- 2. 母区域参数计算 --------------------------
    parentLength = sqrt(area * aspectRatio);  % 母区域长度（m）
    parentWidth = sqrt(area / aspectRatio);   % 母区域宽度（m）
    parentArea = struct( ...
        'length', round(parentLength, 2), ...
        'width', round(parentWidth, 2), ...
        'area', round(area, 2), ...
        'coordinateRange', [0.0, 0.0; round(parentLength, 2), round(parentWidth, 2)], ...
        'aspectRatio', round(aspectRatio, 2) ...
    );

    % -------------------------- 3. 基于轨迹类型的覆盖能力计算（核心改进） --------------------------
    if strcmp(trajType, 'circle')
        % -------------------------- 圆形轨迹参数计算 --------------------------
        % 约束1：飞行时间≤maxCommTime → 最大允许轨迹半径
        R_circle_max_time = (cruiseSpeed * maxCommTime) / (2 * pi);  % 2πR / v = t → R = vt/(2π)
        % 约束2：轨迹半径≥最小转弯半径
        R_circle_min_turn = minTurnRadius;
        % 约束3：覆盖宽度=2R（圆形轨迹覆盖直径）≥通信覆盖需求（子区域宽度≤2R）
        R_circle_min_cover = commRadius;  % 通信半径R → 覆盖宽度2R，轨迹直径需≥2R
        
        % 最终轨迹半径（取三者最小值，满足所有约束）
        R_circle = min(R_circle_max_time, R_circle_min_cover);
        R_circle = max(R_circle, R_circle_min_turn);  % 强制≥最小转弯半径
        
        % 子区域参数（正方形，边长=2R，确保圆形轨迹完全覆盖）
        sub_side = 2 * R_circle;  % 子区域边长（m）
        sub_area_single = sub_side ^ 2;  % 单架UAV覆盖面积（正方形面积，略大于圆形实际覆盖）
        
        % 轨迹关键参数
        traj_params = struct( ...
            'type', 'circle', ...
            'radius', round(R_circle, 2), ...
            'length', round(2 * pi * R_circle, 2), ...  % 轨迹周长
            'min_turn_radius', minTurnRadius ...
        );

    else  % figure8 8字型轨迹
        % -------------------------- 8字型轨迹参数计算 --------------------------
        % 8字型=两个相切圆，单个圆半径R，总轨迹长度=2×(2πR)=4πR
        % 约束1：飞行时间≤maxCommTime → 单个圆最大半径
        R_figure8_max_time = (cruiseSpeed * maxCommTime) / (4 * pi);  % 4πR / v = t → R = vt/(4π)
        % 约束2：单个圆半径≥最小转弯半径
        R_figure8_min_turn = minTurnRadius;
        % 约束3：覆盖范围（长=4R，宽=2R）≥通信需求
        R_figure8_min_cover = max(commRadius / 2, parentWidth / (2 * ceil(sqrt(uavNum))));  % 宽=2R≥通信覆盖
        
        % 最终单个圆半径
        R_figure8 = min(R_figure8_max_time, R_figure8_min_cover);
        R_figure8 = max(R_figure8, R_figure8_min_turn);
        
        % 子区域参数（长方形：长=4R，宽=2R）
        sub_length = 4 * R_figure8;  % 子区域长度（8字型总长度）
        sub_width = 2 * R_figure8;   % 子区域宽度（单个圆直径）
        sub_area_single = sub_length * sub_width;  % 单架UAV覆盖面积
        
        % 轨迹关键参数
        traj_params = struct( ...
            'type', 'figure8', ...
            'single_radius', round(R_figure8, 2), ...
            'length', round(4 * pi * R_figure8, 2), ...  % 总轨迹长度（两个圆周长）
            'min_turn_radius', minTurnRadius ...
        );
    end

    % 所需最小固定翼数量
    requiredUAVMin = ceil(area / sub_area_single);

    % -------------------------- 4. 固定翼数量与轨迹约束充足性判断 --------------------------
    if uavNum < requiredUAVMin
        result.status = 'insufficient_uav';
        result.errorInfo = sprintf('固定翼数量不足，至少需要%d架（当前%d架）', requiredUAVMin, uavNum);
        result.parentArea = parentArea;
        result.subAreas = [];
        result.trajParams = traj_params;
        result.validation = struct( ...
            'coverageComplete', false, ...
            'timeCompliant', false, ...
            'turnRadiusCompliant', true, ...
            'uavSufficient', false, ...
            'singleUAVMaxArea', round(sub_area_single, 2), ...
            'requiredUAVMin', requiredUAVMin, ...
            'usedUAVNum', 0, ...
            'redundantUAVNum', 0 ...
        );
        result.optimization = sprintf('建议增加%d架固定翼，或延长最大通信时间/增大通信半径', requiredUAVMin - uavNum);
        return;
    end

    % 验证轨迹半径是否满足转弯约束（冗余校验）
    if strcmp(trajType, 'circle') && traj_params.radius < minTurnRadius
        result.status = 'turn_radius_error';
        result.errorInfo = sprintf('圆形轨迹半径（%.2fm）小于最小转弯半径（%.2fm），请增大最大通信时间或减小最小转弯半径', traj_params.radius, minTurnRadius);
        result.parentArea = parentArea;
        result.subAreas = [];
        result.trajParams = traj_params;
        result.validation = struct('turnRadiusCompliant', false);
        result.optimization = '';
        return;
    elseif strcmp(trajType, 'figure8') && traj_params.single_radius < minTurnRadius
        result.status = 'turn_radius_error';
        result.errorInfo = sprintf('8字型轨迹单个圆半径（%.2fm）小于最小转弯半径（%.2fm），请增大最大通信时间或减小最小转弯半径', traj_params.single_radius, minTurnRadius);
        result.parentArea = parentArea;
        result.subAreas = [];
        result.trajParams = traj_params;
        result.validation = struct('turnRadiusCompliant', false);
        result.optimization = '';
        return;
    end

    % -------------------------- 5. 子区域网格划分（适配轨迹覆盖形状） --------------------------
    if strcmp(trajType, 'circle')
        % 圆形轨迹：子区域为正方形，按正方形网格划分
        gridSize = floor(sqrt(uavNum));
        M = gridSize;  % 列数（X方向）
        K = gridSize;  % 行数（Y方向）
        
        % 调整网格，确保总覆盖≥母区域
        while M * sub_side < parentLength
            M = M + 1;
        end
        while K * sub_side < parentWidth
            K = K + 1;
        end
        while M * K < requiredUAVMin && M * K < uavNum
            if M <= K
                M = M + 1;
            else
                K = K + 1;
            end
        end
        
        % 最终子区域尺寸（正方形）
        sub_length = parentLength / M;
        sub_width = parentWidth / K;
        sub_side_final = max(sub_length, sub_width);  % 统一为正方形（取较大值，保证覆盖）
        sub_area_single_final = sub_side_final ^ 2;

    else  % figure8：子区域为长方形，按长方形网格划分
        gridSize = floor(sqrt(uavNum));
        M = gridSize;  % 列数（X方向，对应子区域长度）
        K = gridSize;  % 行数（Y方向，对应子区域宽度）
        
        % 调整网格，确保总覆盖≥母区域
        while M * sub_length < parentLength
            M = M + 1;
        end
        while K * sub_width < parentWidth
            K = K + 1;
        end
        while M * K < requiredUAVMin && M * K < uavNum
            if M <= K
                M = M + 1;
            else
                K = K + 1;
            end
        end
        
        % 最终子区域尺寸（长方形）
        sub_length_final = parentLength / M;
        sub_width_final = parentWidth / K;
        sub_area_single_final = sub_length_final * sub_width_final;
    end

    % -------------------------- 6. 子区域详情与巡航路径计算 --------------------------
    subAreas = [];
    subID = 1;
    for j = 0:K-1  % 行索引（Y方向）
        for i = 0:M-1  % 列索引（X方向）
            % 子区域坐标范围
            if strcmp(trajType, 'circle')
                x1 = round(i * sub_side_final, 2);
                y1 = round(j * sub_side_final, 2);
                x2 = round((i + 1) * sub_side_final, 2);
                y2 = round((j + 1) * sub_side_final, 2);
                % 圆形轨迹中心（子区域中心）
                traj_center = [x1 + sub_side_final/2, y1 + sub_side_final/2];
                % 轨迹半径（适配子区域，确保覆盖）
                traj_radius = sub_side_final / 2;
                % 飞行时间
                cruise_time = (2 * pi * traj_radius) / cruiseSpeed;

            else  % figure8
                x1 = round(i * sub_length_final, 2);
                y1 = round(j * sub_width_final, 2);
                x2 = round((i + 1) * sub_length_final, 2);
                y2 = round((j + 1) * sub_width_final, 2);
                % 8字型轨迹中心（子区域中心）
                traj_center = [x1 + sub_length_final/2, y1 + sub_width_final/2];
                % 单个圆半径（适配子区域宽度）
                traj_single_radius = sub_width_final / 2;
                % 飞行时间
                cruise_time = (4 * pi * traj_single_radius) / cruiseSpeed;
            end

            % 子区域结构体
            if strcmp(trajType, 'circle')
                subAreaStruct = struct( ...
                    'subID', subID, ...
                    'coordinateRange', [x1, y1; x2, y2], ...
                    'length', round(sub_side_final, 2), ...
                    'width', round(sub_side_final, 2), ...
                    'area', round(sub_area_single_final, 2), ...
                    'cruisePath', struct( ...
                        'type', 'circle', ...
                        'center', traj_center, ...
                        'radius', round(traj_radius, 2), ...
                        'pathLength', round(2 * pi * traj_radius, 2), ...
                        'cruiseTime', round(cruise_time, 2), ...
                        'maxAllowedTime', maxCommTime, ...
                        'minTurnRadius', minTurnRadius ...
                    ) ...
                );
            else
                subAreaStruct = struct( ...
                    'subID', subID, ...
                    'coordinateRange', [x1, y1; x2, y2], ...
                    'length', round(sub_length_final, 2), ...
                    'width', round(sub_width_final, 2), ...
                    'area', round(sub_area_single_final, 2), ...
                    'cruisePath', struct( ...
                        'type', 'figure8', ...
                        'center', traj_center, ...
                        'singleRadius', round(traj_single_radius, 2), ...
                        'pathLength', round(4 * pi * traj_single_radius, 2), ...
                        'cruiseTime', round(cruise_time, 2), ...
                        'maxAllowedTime', maxCommTime, ...
                        'minTurnRadius', minTurnRadius ...
                    ) ...
                );
            end

            subAreas = [subAreas, subAreaStruct];
            subID = subID + 1;
        end
    end

    % -------------------------- 7. 约束验证结果 --------------------------
    subAreaIssues = [subAreas.area];
    totalSubArea = sum(subAreaIssues);
    coverageComplete = abs(totalSubArea - area) < 1e-6;
    
    % 提取所有子区域的飞行时间，验证时间合规性
    cruiseTimes = arrayfun(@(x) x.cruisePath.cruiseTime, subAreas);
    timeCompliant = all(cruiseTimes <= maxCommTime);
    
    % 验证转弯半径合规性
    if strcmp(trajType, 'circle')
        turnRadiusCompliant = all(arrayfun(@(x) x.cruisePath.radius >= minTurnRadius, subAreas));
    else
        turnRadiusCompliant = all(arrayfun(@(x) x.cruisePath.singleRadius >= minTurnRadius, subAreas));
    end

    usedUAVNum = M * K;
    redundantUAVNum = uavNum - usedUAVNum;

    validationResult = struct( ...
        'coverageComplete', coverageComplete, ...
        'timeCompliant', timeCompliant, ...
        'turnRadiusCompliant', turnRadiusCompliant, ...
        'uavSufficient', true, ...
        'singleUAVMaxArea', round(sub_area_single_final, 2), ...
        'requiredUAVMin', requiredUAVMin, ...
        'usedUAVNum', usedUAVNum, ...
        'redundantUAVNum', redundantUAVNum ...
    );

    % -------------------------- 8. 优化建议 --------------------------
    if redundantUAVNum > 0
        optimization = sprintf('存在%d架冗余固定翼，可选择：\n1. 进一步细分网格，减小子区域面积，提高通信冗余；\n2. 保留冗余UAV作为备用，应对突发故障；\n3. 适当增大轨迹半径，提升覆盖效率（需满足转弯半径约束）。', redundantUAVNum);
    else
        optimization = '固定翼数量刚好满足需求，无冗余，建议预留1-2架备用UAV。';
    end

    % -------------------------- 9. 结果整合 --------------------------
    result.status = 'success';
    result.errorInfo = '';
    result.parentArea = parentArea;
    result.trajParams = traj_params;
    result.subAreas = subAreas;
    result.validation = validationResult;
    result.optimization = optimization;
end