%*****************************************************************
% Discription:  Animate UAV trajectories and searched areas (DYNAMIC VERSION)
%               Animates the drawing of elliptical projections and
%               trajectories, while preserving historical plots.
%
% input:        map                 Map structure
% input:        GS                  Ground station information (unused in plotting)
% input:        UAV                 UAVs structure array
% input:        TAR                 Targets structure array
% input:        OBS                 obstacles structure array
%
% output:       f                   Figure handle
%*****************************************************************
function f = Plot_UAV_Trajectory_Dynamic(map, GS, UAV, TAR, OBS)

%% Animation Settings
animation_pause_time = 0.05; % Seconds to pause between frames

%% Initialize Figure
f = figure('name', 'UAV Trajectory and Projection Area (Animated)');
set(gcf, 'unit', 'inches', 'position', [0, 0, 15, 6]);
grid on; hold on;
[~, uav_num] = size(UAV);
scale = 1;

% Define colors for UAVs
uav_colors = [0, 1, 1;   % 'c' for UAV1
              1, 1, 0;   % 'y' for UAV2
              0, 1, 0;   % 'g' for UAV3
              1, 0, 1;   % 'm' for UAV4
              0, 0, 1];  % 'b' for UAV5

%% Plot Static Objects (Targets and Obstacles)
% Plot target positions
[~, target_num] = size(TAR);
x_t = zeros(1, target_num);
y_t = zeros(1, target_num);
z_t = zeros(1, target_num) + 3;
for k = 1:target_num
    x_t(k) = TAR(k).x;
    y_t(k) = TAR(k).y;
end
dot_tar = scatter3(x_t * scale, y_t * scale, z_t, 100, 'd', ...
    'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', ...
    'DisplayName', 'Target');

% Plot obstacle positions
[~, obs_num] = size(OBS);
cyl_obs = gobjects(1, 1);
if obs_num > 0
    for i = 1:obs_num
        [xo, yo, zo] = cylinder(OBS(i).r * scale);
        xo = xo + OBS(i).x * scale;
        yo = yo + OBS(i).y * scale;
        zo = zo * 100;
        temp_cyl = surf(xo, yo, zo, 'FaceColor', [0.5 0.5 0.5], ...
            'FaceAlpha', 0.1, 'EdgeColor', 'k', ...
            'DisplayName', 'Obstacle');
        if i == 1
            cyl_obs = temp_cyl; % Handle for legend
        else
            set(temp_cyl, 'HandleVisibility', 'off'); % Hide from legend
        end
        text(OBS(i).x * scale, OBS(i).y * scale, 110, sprintf('%d', i), ...
            'FontSize', 12, 'Color', 'k');
    end
else
    % Create a dummy handle if no obstacles exist, so legend doesn't error
    cyl_obs = surf(NaN,NaN,NaN,'DisplayName','Obstacle');
end


%% Initialize Dynamic Plot Handles for Legend
% Initialize trajectory plots with empty data for the legend
traj_handles = gobjects(uav_num, 1);
for k = 1:uav_num
    traj_handles(k) = plot3(NaN, NaN, NaN, '-', ...
        'Color', uav_colors(k,:), 'LineWidth', 2, ...
        'DisplayName', sprintf('UAV%d Trajectory', k));
end

% Initialize search area patches with empty data for the legend
dot_cover_handles = gobjects(uav_num, 1);
for k = 1:uav_num
    dot_cover_handles(k) = patch(NaN, NaN, uav_colors(k,:), ...
        'FaceAlpha', 0.25, 'EdgeColor', uav_colors(k,:), ...
        'DisplayName', sprintf('UAV%d Search Area', k));
end


%% Figure Settings and Legend
xlabel('$X/m$', 'Interpreter', 'latex');
ylabel('$Y/m$', 'Interpreter', 'latex');
zlabel('$Z/m$', 'Interpreter', 'latex');
set(gca, 'FontName', 'Times New Roman', 'FontSize', 16);
xlim([map.x_min * scale, map.x_max * scale]);
ylim([map.y_min * scale, map.y_max * scale]);
view(3);
box on; grid on;

% Generate the legend once, using the initialized handles
all_handles = [traj_handles; dot_cover_handles; dot_tar; cyl_obs];
valid = isgraphics(all_handles);
legend(all_handles(valid), 'Location', 'eastoutside', ...
    'FontSize', 16, 'NumColumns', 1);


%% Animation Loop
% Determine the maximum number of steps to animate
max_steps = 0;
for k = 1:uav_num
    if ~isempty(UAV(k).search_state_history)
        max_steps = max(max_steps, size(UAV(k).search_state_history, 1));
    end
end

% Loop through each time step and update the plot
for n = 1:max_steps
    % Update the title with the current time step
    % title(sprintf('Mission Time Step: %d / %d', n, max_steps));

    for k = 1:uav_num
        % Check if the UAV has data for this time step
        has_state_data = ~isempty(UAV(k).search_state_history) && n <= size(UAV(k).search_state_history, 1);
        has_ellipse_data = ~isempty(UAV(k).search_ellipse_history) && n <= size(UAV(k).search_ellipse_history, 1);

        % 1. Plot new elliptical projection for the current step
        if has_state_data && has_ellipse_data
            a = UAV(k).search_ellipse_history(n, 1);
            b = UAV(k).search_ellipse_history(n, 2);
            xc = UAV(k).search_state_history(n, 1);
            yc = UAV(k).search_state_history(n, 2);
            rotation_angle = UAV(k).search_state_history(n, 8);
            
            t_ellipse = linspace(0, 2*pi, 100);
            x_ellipse = xc + a*cos(t_ellipse)*cos(rotation_angle) - b*sin(t_ellipse)*sin(rotation_angle);
            y_ellipse = yc + a*cos(t_ellipse)*sin(rotation_angle) + b*sin(t_ellipse)*cos(rotation_angle);
            
            % Draw the new patch, but turn its handle visibility off so it
            % doesn't get added to the legend.
            patch(x_ellipse * scale, y_ellipse * scale, uav_colors(k,:), ...
                'FaceAlpha', 0.25, 'EdgeColor', uav_colors(k,:), ...
                'HandleVisibility', 'off');
        end

        % 2. Update the trajectory line up to the current step
        if has_state_data
            Traj_x = UAV(k).search_state_history(1:n, 1);
            Traj_y = UAV(k).search_state_history(1:n, 2);
            Traj_z = UAV(k).search_state_history(1:n, 3);
            
            % Update the data of the existing trajectory plot handle
            set(traj_handles(k), 'XData', Traj_x * scale, ...
                                 'YData', Traj_y * scale, ...
                                 'ZData', Traj_z);
        end
    end

    % Force the figure to render the updates
    drawnow;
    
    % Pause to create animation effect
    pause(animation_pause_time);
end

% Set final title
% title(sprintf('Mission Complete (Total Steps: %d)', max_steps));
hold off;

end