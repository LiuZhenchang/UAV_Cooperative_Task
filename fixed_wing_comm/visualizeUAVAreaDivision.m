function visualizeUAVAreaDivision(result)
    % 可视化固定翼通信中继区域划分结果（圆形/8字型轨迹+转弯半径标注）
    % 输入：result - 区域划分函数（divideTaskAreaForUAVRelay）的输出结构体

    % 检查输入合法性
    if ~isfield(result, 'status') || strcmp(result.status, 'success') ~= 1
        error('请输入区域划分成功的结果结构体！');
    end

    % -------------------------- 1. 创建图形窗口 --------------------------
    figure('Position', [100, 100, 1000, 800]);
    hold on;
    grid on;
    axis equal;
    xlabel('X坐标 (m)', 'FontSize', 12);
    ylabel('Y坐标 (m)', 'FontSize', 12);
    trajType = result.trajParams.type;
    title(sprintf('固定翼通信中继区域划分与%s轨迹可视化（最小转弯半径：%.2fm）', trajType, result.trajParams.min_turn_radius), 'FontSize', 14, 'FontWeight', 'bold');

    % -------------------------- 2. 绘制母区域边界 --------------------------
    parent = result.parentArea;
    parentVertices = [
        0, 0;
        parent.length, 0;
        parent.length, parent.width;
        0, parent.width;
        0, 0
    ];
    plot(parentVertices(:, 1), parentVertices(:, 2), 'b-', 'LineWidth', 2, 'DisplayName', '母区域边界');

    % -------------------------- 3. 绘制子区域边界与巡航轨迹（核心改进） --------------------------
    colors = lines(length(result.subAreas));  % 差异化颜色
    for i = 1:length(result.subAreas)
        sub = result.subAreas(i);
        color = colors(i, :);
        cruisePath = sub.cruisePath;

        % 3.1 绘制子区域边界
        subVertices = [
            sub.coordinateRange(1, 1), sub.coordinateRange(1, 2);
            sub.coordinateRange(2, 1), sub.coordinateRange(1, 2);
            sub.coordinateRange(2, 1), sub.coordinateRange(2, 2);
            sub.coordinateRange(1, 1), sub.coordinateRange(2, 2);
            sub.coordinateRange(1, 1), sub.coordinateRange(1, 2)
        ];
        plot(subVertices(:, 1), subVertices(:, 2), 'Color', color, 'LineWidth', 1.5, ...
             'DisplayName', sprintf('子区域%d', sub.subID));

        % 3.2 绘制巡航轨迹（圆形/8字型）
        if strcmp(trajType, 'circle')
            % 圆形轨迹：极坐标转直角坐标
            theta = linspace(0, 2*pi, 200);  % 200个点保证轨迹平滑
            circleX = cruisePath.center(1) + cruisePath.radius * cos(theta);
            circleY = cruisePath.center(2) + cruisePath.radius * sin(theta);
            plot(circleX, circleY, 'Color', color, 'LineWidth', 2, 'LineStyle', '-', ...
                 'DisplayName', sprintf('子区域%d轨迹', sub.subID));

            % 标注转弯半径（轨迹半径=转弯半径）
            radiusText = sprintf('R=%.1fm', cruisePath.radius);
            text(cruisePath.center(1) + cruisePath.radius, cruisePath.center(2), radiusText, ...
                 'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle', ...
                 'FontSize', 8, 'Color', color, 'FontWeight', 'bold');

        else  % figure8 8字型轨迹（两个相切圆）
            % 8字型由两个圆组成，圆心间距=2×单个圆半径
            center1 = [cruisePath.center(1) - cruisePath.singleRadius, cruisePath.center(2)];  % 左圆中心
            center2 = [cruisePath.center(1) + cruisePath.singleRadius, cruisePath.center(2)];  % 右圆中心
            
            % 左圆（顺时针）
            theta1 = linspace(pi/2, 5*pi/2, 150);
            circleX1 = center1(1) + cruisePath.singleRadius * cos(theta1);
            circleY1 = center1(2) + cruisePath.singleRadius * sin(theta1);
            % 右圆（逆时针）
            theta2 = linspace(3*pi/2, pi/2, 150);
            circleX2 = center2(1) + cruisePath.singleRadius * cos(theta2);
            circleY2 = center2(2) + cruisePath.singleRadius * sin(theta2);
            
            % 绘制8字型轨迹
            plot([circleX1, circleX2], [circleY1, circleY2], 'Color', color, 'LineWidth', 2, 'LineStyle', '-', ...
                 'DisplayName', sprintf('子区域%d轨迹', sub.subID));

            % 标注单个圆半径（转弯半径）
            radiusText = sprintf('R=%.1fm', cruisePath.singleRadius);
            text(center1(1) - cruisePath.singleRadius, center1(2), radiusText, ...
                 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle', ...
                 'FontSize', 8, 'Color', color, 'FontWeight', 'bold');
        end

        % 3.3 标注子区域ID和飞行时间
        text(sub.coordinateRange(1, 1) + sub.length/2, sub.coordinateRange(1, 2) + sub.width/2, ...
             sprintf('ID:%d\nT=%.0fs', sub.subID, cruisePath.cruiseTime), ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
             'FontSize', 9, 'Color', color, 'FontWeight', 'bold');
    end

    % -------------------------- 4. 绘制通信覆盖范围示意 --------------------------
    firstSub = result.subAreas(1);
    commRadius = firstSub.width / 2;  % 通信半径=子区域宽度的1/2
    midX = firstSub.coordinateRange(1, 1) + firstSub.length/2;
    midY = firstSub.coordinateRange(1, 2) + firstSub.width/2;
    theta = linspace(0, 2*pi, 100);
    coverX = midX + commRadius * cos(theta);
    coverY = midY + commRadius * sin(theta);
    plot(coverX, coverY, 'r:', 'LineWidth', 1, 'DisplayName', '通信半径示意（第一架UAV）');

    % -------------------------- 5. 图形美化与图例 --------------------------
    legend('Location', 'best', 'FontSize', 10);
    grid minor;
    hold off;

    % -------------------------- 6. 输出关键信息 --------------------------
    if result.validation.coverageComplete
        coverageStr = '✅ 完整';
    else
        coverageStr = '❌ 不完整';
    end
    if result.validation.timeCompliant
        timeStr = '✅ 合规';
    else
        timeStr = '❌ 不合规';
    end
    if result.validation.turnRadiusCompliant
        turnRadiusStr = '✅ 合规';
    else
        turnRadiusStr = '❌ 不合规';
    end

    fprintf('\n=== 区域划分关键信息 ===\n');
    fprintf('轨迹类型：%s，最小转弯半径：%.2fm\n', trajType, result.trajParams.min_turn_radius);
    fprintf('母区域：长度=%.2fm，宽度=%.2fm，面积=%.2fm²\n', parent.length, parent.width, parent.area);
    fprintf('子区域总数：%d 个，单区域面积=%.2fm²\n', length(result.subAreas), result.subAreas(1).area);
    fprintf('固定翼使用数量：%d 架，冗余数量：%d 架\n', result.validation.usedUAVNum, result.validation.redundantUAVNum);
    fprintf('覆盖完整性：%s，时间合规性：%s，转弯半径合规性：%s\n', coverageStr, timeStr, turnRadiusStr);
end