%********************************************************************************
% Discription:  Animate UAV search and tracking phases in a single figure.
%               (MODIFIED to meet specific user requests)
%               1. Legend separately labels each UAV's trajectory and search area.
%               2. Cumulative search areas are cleared after Phase 1.
%               3. Legend entry for "Search Area" dynamically changes to "FOV" for Phase 2.
%
% input:        map                 Map structure
% input:        GS                  Ground station information (unused)
% input:        UAV_Coordinate      UAVs structure array
% input:        TAR                 Targets structure array
% input:        OBS                 obstacles structure array
%
% output:       f                   Figure handle
%********************************************************************************
function f = Plot_UAV_Animation(map, GS, uav, TAR, OBS)
%% initialize
f = figure('Name', 'UAV Search and Tracking Mission', 'WindowState', 'maximized');
set(gcf, 'unit', 'inches', 'position', [0, 0, 16, 8]);
ax = gca;
hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');
view([10,50]);

numUAVs = length(uav);
numTargets = length(TAR);
numObs = length(OBS);
animation_pause_time = 0.05;

uav_colors = [0, 1, 1;   % 'c'
              1, 1, 0;   % 'y'
              0, 1, 0;   % 'g'
              1, 0, 1;   % 'm'
              0, 0, 1;   % 'b'
              1, 0, 0];  % 'r'

%% MODIFIED SECTION: Initialize plot objects and prepare for detailed legend
all_legend_handles = [];

% Plot the initial obstacle positions.
% if exist('OBS', 'var') && ~isempty(OBS)
%     numObs = length(OBS);
%     for j = 1:numObs
%         obs = OBS(j);
%         [xo, yo, zo] = cylinder(obs.r, 50);
%         xo = xo + obs.x; yo = yo + obs.y; zo = zo * 100;
%         temp_cyl = surf(ax, xo, yo, zo, 'FaceColor', [0.6 0.6 0.6], 'FaceAlpha', 0.2, 'EdgeColor', 'black');
%         if j == 1  % Include only the first obstacle in the legend.
%             set(temp_cyl, 'DisplayName', 'Obstacle');
%             all_legend_handles(end+1) = temp_cyl;
%         else
%             set(temp_cyl, 'HandleVisibility', 'off');
%         end
%         text(ax, obs.x, obs.y, 110, sprintf('OBS %d', j), 'FontName', 'Times New Roman', 'FontSize', 10, 'Color', 'k');
%     end
% end

% Initialize UAV plots and create specific legend entries for each
uav_points = gobjects(numUAVs, 1);
uav_trajs = gobjects(numUAVs, 1);
uav_search_area_legends = gobjects(numUAVs, 1);

for i = 1:numUAVs
    uav_points(i) = plot3(ax, NaN, NaN, NaN, 'o', 'MarkerSize', 10, ...
        'MarkerFaceColor', uav_colors(i, :), 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
        'DisplayName', sprintf('UAV %d', i));
    
    uav_trajs(i) = plot3(ax, NaN, NaN, NaN, 'LineWidth', 2, 'Color', uav_colors(i, :), ...
        'DisplayName', sprintf('UAV %d Trajectory', i));
        
    % Dummy patch for search area legend (will be renamed later for Phase 2)
    uav_search_area_legends(i) = patch(ax, NaN, NaN, uav_colors(i,:), 'FaceAlpha', 0.15, 'EdgeColor','none',...
        'DisplayName', sprintf('UAV %d Search Area', i));
end
all_legend_handles = [all_legend_handles, uav_points', uav_trajs', uav_search_area_legends'];


% Initialize Target plots
target_points = gobjects(numTargets, 1);
target_trajs = gobjects(numTargets, 1);
if numTargets > 0
    target_points(1) = plot3(ax, NaN, NaN, NaN, 'd', 'MarkerSize', 12, ...
        'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, 'DisplayName', 'Target');
    target_trajs(1) = plot3(ax, NaN, NaN, NaN, '--', 'Color', 'r', 'LineWidth', 1.5, 'DisplayName', 'Target Trajectory');
    all_legend_handles(end+1) = target_points(1);
    all_legend_handles(end+1) = target_trajs(1);
    for k = 2:numTargets
        target_points(k) = plot3(ax, NaN, NaN, NaN, 'd', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        target_trajs(k) = plot3(ax, NaN, NaN, NaN, '--', 'Color', 'r', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
end

%%  Figure settings and UNIFIED LEGEND
xlabel(ax, '$X/m$', 'Interpreter', 'latex'); ylabel(ax, '$Y/m$', 'Interpreter', 'latex'); zlabel(ax, '$Z/m$', 'Interpreter', 'latex');
set(ax, 'FontName', 'Times New Roman', 'FontSize', 16);
xlim([map.x_min,map.x_max]); ylim([map.y_min,map.y_max]); zlim([map.z_min,map.z_max]);

valid_handles = all_legend_handles(isgraphics(all_legend_handles));
lgd = legend(valid_handles, 'Location', 'eastoutside', 'NumColumns', 1);
lgd.FontSize = 14;
lgd.FontName = 'Times New Roman';


%% phase search
title(ax, 'Search+Track', 'FontName', 'Times New Roman', 'FontSize', 18);

max_search_steps = size(uav(1).search_state_history, 1);
cumulative_fov_patches = cell(numUAVs, 1);

new_patch = gobjects(numUAVs, 1);
new_surf = gobjects(numObs, 1);

for t = 1:max_search_steps
    for i = 1:numUAVs
        if t <= size(uav(i).search_state_history, 1)
            traj = uav(i).search_state_history(1:t, 1:3);
            set(uav_trajs(i), 'XData', traj(:,1), 'YData', traj(:,2), 'ZData', traj(:,3));
            set(uav_points(i), 'XData', traj(end,1), 'YData', traj(end,2), 'ZData', traj(end,3));

            if t <= size(uav(i).search_ellipse_history, 1)
                a = uav(i).search_ellipse_history(t, 1); b = uav(i).search_ellipse_history(t, 2);
                xc = uav(i).search_state_history(t, 1); yc = uav(i).search_state_history(t, 2);
                rot_angle = uav(i).search_state_history(t, 8);

                t_ellipse = linspace(0, 2*pi, 100);
                x_e = xc + a*cos(t_ellipse)*cos(rot_angle) - b*sin(t_ellipse)*sin(rot_angle);
                y_e = yc + a*cos(t_ellipse)*sin(rot_angle) + b*sin(t_ellipse)*cos(rot_angle);
                
                if uav(i).search_state_history(t, 9)~=0
                    if isgraphics(new_patch(i))
                        delete(new_patch(i));
                    end
                    new_patch(i) = patch(ax, x_e, y_e, uav_colors(i,:), 'FaceAlpha', 0.4, 'EdgeColor', 'k', 'LineWidth', 1, 'HandleVisibility', 'off');
                else
                    % Draw the conical search field of view.
                    uav_yaw=uav(i).search_state_history(t, 5);
                    half_fov=deg2rad(120)/2;
                    angles = linspace(uav_yaw - half_fov, uav_yaw + half_fov, 100);
    
                    % Compute the cone boundary coordinates.
                    max_range=150;  % 150 m
                    x_cone = [xc, xc + max_range * cos(angles)];
                    y_cone = [yc, yc + max_range * sin(angles)];
                        
                    % Repeat the first vertex to close the polygon.
                    x_patch = [x_cone, xc];
                    y_patch = [y_cone, yc];
                        
                    new_patch(i) = patch(ax, x_patch, y_patch, uav_colors(i,:), 'FaceAlpha', 0.15, 'EdgeColor', uav_colors(i,:)', 'HandleVisibility', 'off');
                end
                    cumulative_fov_patches{i} = [cumulative_fov_patches{i}, new_patch];
            end
        end
    end
    for k = 1:numTargets
        if isfield(TAR(k), 'history_search') && t <= size(TAR(k).history_search, 1)
            target_traj_hist = [TAR(k).history_search(1:t, :), zeros(t, 1)];
            set(target_trajs(k), 'XData', target_traj_hist(:,1), 'YData', target_traj_hist(:,2), 'ZData', target_traj_hist(:,3));
            set(target_points(k), 'XData', target_traj_hist(end,1), 'YData', target_traj_hist(end,2), 'ZData', target_traj_hist(end,3));
        end
    end
    % Plot moving obstacles.
    for j = 1:numObs
        obs = OBS(j);
        [xo, yo, zo] = cylinder(obs.r, 50);
        xo = xo + obs.history_position(t,1); yo = yo + obs.history_position(t,2); zo = zo * 100;
        if isgraphics(new_surf(j))
            delete(new_surf(j));
        end
        new_surf(j) = surf(ax, xo, yo, zo, 'FaceColor', '#9d8252', 'FaceAlpha', 0.2);
        if j == 1 % Include only the first obstacle in the legend.
            set(new_surf(j), 'DisplayName', 'Obstacle');
            all_legend_handles(end+1) = new_surf(j);
        else
            set(new_surf(j), 'HandleVisibility', 'off');
        end
    end

    drawnow;
    pause(animation_pause_time);
end
% pause(0.5); 

%% Transition between phases
% % Step 1: Clear search phase visuals (the cumulative patches)
% for i = 1:numUAVs
%     if ~isempty(cumulative_fov_patches{i}) && all(isgraphics(cumulative_fov_patches{i}))
%         delete(cumulative_fov_patches{i});
%     end
% end
% 
% % Step 2: MODIFIED - Instead of hiding, rename legend entries and update style for Phase 2
% for i = 1:numUAVs
%     set(uav_search_area_legends(i), ...
%         'DisplayName', sprintf('UAV%d FOV', i), ...  
%         'FaceAlpha', 0.4, ...                        
%         'EdgeColor', 'k');                           
% end


%% phase tracking
% title(ax, 'Phase 2: Tracking', 'FontName', 'Times New Roman', 'FontSize', 18);
% 
% % Reset trajectories for the tracking phase
% for i = 1:numUAVs
%     set(uav_trajs(i), 'XData', [], 'YData', [], 'ZData', []);
% end
% for k = 1:numTargets
%     set(target_trajs(k), 'XData', [], 'YData', [], 'ZData', []);
% end
% 
% tracking_fov_handles = gobjects(numUAVs, 1);
% max_tracking_steps = size(uav(1).state_history, 1);
% 
% for t = 1:max_tracking_steps
%     for i = 1:numUAVs
%         if t <= size(uav(i).state_history, 1)
%             traj = uav(i).state_history(1:t, 1:3);
%             set(uav_trajs(i), 'XData', traj(:,1), 'YData', traj(:,2), 'ZData', traj(:,3));
%             set(uav_points(i), 'XData', traj(end,1), 'YData', traj(end,2), 'ZData', traj(end,3));
% 
%             if isgraphics(tracking_fov_handles(i))
%                 delete(tracking_fov_handles(i));
%             end
%             if t <= size(uav(i).ellipse_history, 1)
%                 a = uav(i).ellipse_history(t, 1); b = uav(i).ellipse_history(t, 2);
%                 xc = uav(i).state_history(t, 1); yc = uav(i).state_history(t, 2);
%                 rot_angle = uav(i).state_history(t, 8);
% 
%                 t_ellipse = linspace(0, 2*pi, 100);
%                 x_e = xc + a*cos(t_ellipse)*cos(rot_angle) - b*sin(t_ellipse)*sin(rot_angle);
%                 y_e = yc + a*cos(t_ellipse)*sin(rot_angle) + b*sin(t_ellipse)*cos(rot_angle);
% 
%                 tracking_fov_handles(i) = patch(ax, x_e, y_e, uav_colors(i,:), ...
%                     'FaceAlpha', 0.4, 'EdgeColor', 'k', 'LineWidth', 1, 'HandleVisibility', 'off');
%             end
%         end
%     end
% 
%     for k = 1:numTargets
%         if t <= size(TAR(k).history_position, 1)
%             target_traj_hist = [TAR(k).history_position(1:t, :), zeros(t, 1)];
%             set(target_trajs(k), 'XData', target_traj_hist(:,1), 'YData', target_traj_hist(:,2), 'ZData', target_traj_hist(:,3));
%             set(target_points(k), 'XData', target_traj_hist(end,1), 'YData', target_traj_hist(end,2), 'ZData', target_traj_hist(end,3));
%         end
%     end
% 
%     drawnow;
%     pause(animation_pause_time);
% end

%% Finalize
% title(ax, 'Mission Complete', 'FontName', 'Times New Roman', 'FontSize', 18);
hold(ax, 'off');
end