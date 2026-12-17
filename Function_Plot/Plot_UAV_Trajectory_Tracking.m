%*****************************************************************
% Discription:  Animate UAV trajectories, targets, and obstacles
%               Style modified based on the reference code.
% input:        map                 Map structure
% input:        UAV_Coordinate      UAVs structure array
% input:        TAR                 Targets structure array
% input:        OBS                 obstacles structure array
% output:       f                   Figure handle
%*****************************************************************
function f = Plot_UAV_Trajectory_Tracking(map, UAV_Coordinate, OBS, TAR)
%% initialize
f = figure('name', 'UAV Trajectory Tracking');
set(gcf, 'unit', 'inches', 'position', [0, 0, 15, 7]); 
hold on;
grid on;
box on; 

numUAVs = length(UAV_Coordinate); %numbers of uav
N = size(UAV_Coordinate(1).state_history, 1);  %max tracking step


uav_colors =  [0, 1, 1;   % 'c'
              1, 1, 0;   % 'y'
              0, 1, 0;   % 'g'
              1, 0, 1;   % 'm'
              0, 0, 1;   % 'b'
              1, 0, 0];  % 'r' 
uav_markers = {'o', 'o', 'o', 'o', 'o', 'o'};

numTargets = length(TAR);
target_color = 'r';

%% plot OBS
cyl_obs = gobjects(1); 
if exist('OBS', 'var') && ~isempty(OBS)
    numObs = length(OBS);
    for j = 1:numObs
        obs = OBS(j);
        [xo, yo, zo] = cylinder(obs.r, 50);
        xo = xo + obs.x;
        yo = yo + obs.y;
        zo = zo * 100; 

        temp_cyl = surf(xo, yo, zo, 'FaceColor', [0.6 0.6 0.6], 'FaceAlpha', 0.1, 'EdgeColor', 'black');
        if j == 1
            cyl_obs = temp_cyl; 
        end
        s = sprintf('%d', j);
        text(obs.x, obs.y, 110, s, 'FontName', 'Times New Roman', 'FontSize', 12);
    end
end

%% UAV&TAR ini(dynamic object)
%UAV
traj_lines = gobjects(numUAVs, 1);
point_markers = gobjects(numUAVs, 1);
for i = 1:numUAVs
    traj_lines(i) = plot3(NaN, NaN, NaN, 'k', 'LineWidth', 2,'Color',uav_colors(i,:));
    point_markers(i) = plot3(NaN, NaN, NaN, uav_markers{i}, 'MarkerSize', 8, ...
                             'MarkerFaceColor', uav_colors(i,:), 'MarkerEdgeColor', 'k');
end

% TAR
target_traj_lines = gobjects(numTargets, 1);
target_point_markers = gobjects(numTargets, 1);
dot_tar = gobjects(1);
for k = 1:numTargets
  
    target_traj_lines(k) = plot3(NaN, NaN, NaN, '--', 'Color', target_color, 'LineWidth', 1);
    target_point_markers(k) = plot3(NaN, NaN, NaN, 'd', 'MarkerSize', 10, ...
                                    'MarkerFaceColor', target_color, 'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
    if k == 1
        dot_tar = target_point_markers(k); 
    end
end
ellipse_handles = gobjects(numUAVs, 1);

%% LEGEND/FIGURE SET
xlabel('$X/m$', 'Interpreter', 'latex');
ylabel('$Y/m$', 'Interpreter', 'latex');
zlabel('$Z/m$', 'Interpreter', 'latex');
title('UAVs, Targets and Obstacles Dynamic Trajectory', 'FontName', 'Times New Roman', 'FontSize', 18);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 16);

xlim([map.x_min, map.x_max]);
ylim([map.y_min, map.y_max]);
zlim([map.z_min, map.z_max]);

view(3); 

legend_handles = [];
legend_labels = {};

% UAV
switch numUAVs
    case 4
        legend_handles = [point_markers(1), point_markers(2), point_markers(3), point_markers(4), ...
                          traj_lines(1), dot_tar];
        legend_labels = {'UAV1 current point', 'UAV2 current point', 'UAV3 current point', 'UAV4 current point', ...
                         'UAV trajectory', 'Target'};
    case 5
        legend_handles = [point_markers(1), point_markers(2), point_markers(3), point_markers(4), point_markers(5), ...
                          traj_lines(1), dot_tar];
        legend_labels = {'UAV1 current point', 'UAV2 current point', 'UAV3 current point', 'UAV4 current point', 'UAV5 current point',...
                         'UAV trajectory', 'Target'};
    otherwise
        for i = 1:numUAVs
            legend_handles(end+1) = point_markers(i);
            legend_labels{end+1} = sprintf('UAV%d current point', i);
        end
        legend_handles(end+1) = traj_lines(1);
        legend_labels{end+1} = 'UAV trajectory';
        legend_handles(end+1) = dot_tar;
        legend_labels{end+1} = 'Target';
end

if exist('OBS', 'var') && ~isempty(OBS) && isgraphics(cyl_obs)
    legend_handles(end+1) = cyl_obs;
    legend_labels{end+1} = 'Obstacle';
end

lgd = legend(legend_handles, legend_labels);
lgd.Location = 'eastoutside';
lgd.Orientation = 'vertical';
lgd.NumColumns = 1;
lgd.FontSize = 16;
lgd.FontName = 'Times New Roman';

%% Animation loop
for t = 1:N
    % UAV traj update
    for i = 1:numUAVs
        trajectory = UAV_Coordinate(i).state_history(1:t, 1:3);
        set(traj_lines(i), 'XData', trajectory(:,1), 'YData', trajectory(:,2), 'ZData', trajectory(:,3));
        set(point_markers(i), 'XData', trajectory(end,1), 'YData', trajectory(end,2), 'ZData', trajectory(end,3));
        if isgraphics(ellipse_handles(i))
            delete(ellipse_handles(i));
        end
        ellipse_handles(i) = EllipsePlot(UAV_Coordinate, i, t, uav_colors);
    end
    
    % tar traj update
    for k = 1:numTargets
        if size(TAR(k).history_position, 1) >= t
            target_traj = [TAR(k).history_position(1:t, :), zeros(t, 1)];
            set(target_traj_lines(k), 'XData', target_traj(:,1), 'YData', target_traj(:,2), 'ZData', target_traj(:,3));
            set(target_point_markers(k), 'XData', target_traj(end,1), 'YData', target_traj(end,2), 'ZData', target_traj(end,3));
        end
    end
    
    drawnow;
    pause(0.1);  
end
hold off;
end