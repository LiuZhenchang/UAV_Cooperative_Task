%*****************************************************************
% Description:  Plot the drone's flight path and search area.
% Draw an elliptical projection map and provide enhanced visualization.
% - Includes target and obstacle trajectories.
% Input:        map                 Map structure
% Input:        GS                  Ground station information
% Input:        UAV                 UAVs structure array (expects .search_state_history & .search_ellipse_history)
% Input:        TAR                 Targets structure array (with trajectory_history field)
% Input:        OBS                 obstacles structure array (with trajectory_history field)
% Output:       f                   Figure handle
%*****************************************************************
% V1_Plot_SAT_Trajectory(map, GS, UAV_Coordinate, TAR, OBS)
function f = V1_Plot_SAT_Trajectory(map, GS, UAV, TAR, OBS)
    %% Initialize figure with academic paper settings
    f = figure('name', 'UAV, Target, and Obstacle Trajectories');
    set(gcf, 'Position', [100, 100, 1200, 600]); % Adjusted for better aspect ratio
    
    % Set figure for better export quality
    set(gcf, 'Color', 'w', 'InvertHardcopy', 'off'); % White background
    set(gcf, 'Renderer', 'painters'); % Vector graphics renderer  painters
    
    hold on; grid on; box on;
    axis equal; % Keep aspect ratio equal for proper visualization
    
    [~, uav_num] = size(UAV);
    scale = 1;
    
    %% Define optimized color scheme (academic-friendly)
    uav_colors = lines(uav_num); % Use MATLAB's lines colormap for distinguishable colors
    
    %% Define colors for targets and obstacles
    % Target colors (different shades of red/orange)
    if ~isempty(TAR)
        target_num = size(TAR, 2);
        target_colors = autumn(target_num); % Autumn colormap for targets
        % If too many targets, use a single color
        if target_num > 6
            target_colors = repmat([0.85, 0.33, 0.10], target_num, 1); % All targets same orange-red
        end
    else
        target_num = 0;
    end
    
    % Obstacle colors (different shades of gray/blue)
    if ~isempty(OBS)
        obs_num = size(OBS, 2);
        obstacle_colors = gray(obs_num + 2); % Gray colormap for obstacles
        obstacle_colors = obstacle_colors(2:end-1, :); % Skip very dark and very light grays
    else
        obs_num = 0;
    end
    
    %% Plot UAV Elliptical Projections (with transparency hierarchy)
    ax_main = gca;
    set(ax_main, 'Layer', 'top'); % Put axes on top
    
    % Pre-allocate handles for legend
    search_area_handles = gobjects(uav_num, 1);
    uav_traj_handles = gobjects(uav_num, 1);
    target_traj_handles = gobjects(target_num, 1);
    obstacle_traj_handles = gobjects(obs_num, 1);
    
    %% Plot UAV search areas (circles) - FIRST for layering
    for k = 1:uav_num
        if isempty(UAV(k).search_state_history) || isempty(UAV(k).search_ellipse_history)
            continue;
        end
        
        num_steps = size(UAV(k).search_state_history, 1);
        step_skip = 1;  % Plot every ellipse
        
        ellipse_counter = 0;
        FaceAlpha_value=0.15;

        for n = 1:step_skip:num_steps
            a = UAV(k).search_ellipse_history(n,1);
            b = UAV(k).search_ellipse_history(n,2);
            xc = UAV(k).search_state_history(n,1);
            yc = UAV(k).search_state_history(n,2);
            rotation_angle = UAV(k).search_state_history(n,8);
            t_ellipse = linspace(0, 2*pi, 100);
            x_ellipse = xc + a*cos(t_ellipse)*cos(rotation_angle) - b*sin(t_ellipse)*sin(rotation_angle);
            y_ellipse = yc + a*cos(t_ellipse)*sin(rotation_angle) + b*sin(t_ellipse)*cos(rotation_angle);
            
            % Plot ellipse with edge for better visibility
            h = patch(x_ellipse * scale, y_ellipse * scale, uav_colors(k, :), ...
                'FaceAlpha', FaceAlpha_value, ... % Reduced transparency for cleaner look
                'EdgeColor', uav_colors(k, :), ...
                'EdgeAlpha', 0.3, ...
                'LineWidth', 0.5, ...
                'LineStyle', '--', ...
                'DisplayName', sprintf('UAV%d FOV', k));
            
            if ellipse_counter == 0
                search_area_handles(k) = h;
                ellipse_counter = ellipse_counter + 1;
            end
            if n >= UAV(k).target_info(UAV(k).TAR_id,1)
                FaceAlpha_value=0.01;
            end
        end       
        end
    
    %% Plot obstacle trajectories
    for i = 1:obs_num
        % Extract obstacle trajectory
        obs_traj = OBS(i).history_position;
        
        % Check if trajectory has at least 2 points
        if size(obs_traj, 1) >= 2
            % Plot obstacle trajectory
            obstacle_traj_handles(i) = plot3(obs_traj(1:4:100, 1) * scale, ...
                                             obs_traj(1:4:100, 2) * scale, ...
                                             zeros(25, 1), ... % Obstacles are at ground level
                                             'LineWidth', 2, ...
                                             'Color', obstacle_colors(i, :), ...
                                             'LineStyle', ':', ... % Dotted line for obstacles
                                             'DisplayName', sprintf('Obstacle%d Trajectory', i));
            
            % Mark start and end points
            plot3(obs_traj(1, 1) * scale, obs_traj(1, 2) * scale, 0, ...
                'o', 'MarkerSize', 6, 'MarkerFaceColor', [0, 0.5, 0], 'MarkerEdgeColor', 'k');
            plot3(obs_traj(100, 1) * scale, obs_traj(100, 2) * scale, 0, ...
                'o', 'MarkerSize', 6, 'MarkerFaceColor', [0.5, 0, 0], 'MarkerEdgeColor', 'k');
        end
    end
    
    %% Plot target trajectories
    for k = 1:target_num
        % Extract target trajectory
        tar_traj = TAR(k).history_position;

        % Check if trajectory has at least 2 points
        if size(tar_traj, 1) >= 2
            % Plot target trajectory
            target_traj_handles(k) = plot3(tar_traj(1:11:100, 1) * scale, ...
                                           tar_traj(1:11:100, 2) * scale, ...
                                           zeros(10, 1) + 2, ... % Slightly above ground
                                           'LineWidth', 2.0, ...
                                           'Color', target_colors(k, :), ...
                                           'LineStyle', '-.', ... % Dash-dot line for targets
                                           'DisplayName', sprintf('Target%d Trajectory', k));

            % Mark start and end points with special markers
            plot3(tar_traj(1, 1) * scale, tar_traj(1, 2) * scale, 2, ...
                'p', 'MarkerSize', 12, 'MarkerFaceColor', [0, 0.7, 0], 'MarkerEdgeColor', 'k');
            % plot3(tar_traj(end, 1) * scale, tar_traj(end, 2) * scale, 2, ...
            %     'h', 'MarkerSize', 10, 'MarkerFaceColor', [0.7, 0, 0], 'MarkerEdgeColor', 'k');
        end
    end
    
    %% Plot UAV trajectories with enhanced styling
    for k = 1:uav_num
        if isempty(UAV(k).search_state_history)
            continue;
        end
        
        Traj_x = UAV(k).search_state_history(:, 1);
        Traj_y = UAV(k).search_state_history(:, 2);
        Traj_z = UAV(k).search_state_history(:, 3);
        
        % Plot trajectory with varying line width for emphasis
        uav_traj_handles(k) = plot3(Traj_x * scale, Traj_y * scale, Traj_z, ...
            'LineWidth', 2, ... % Thicker line
            'Color', uav_colors(k, :), ...
            'DisplayName', sprintf('UAV%d Trajectory', k));
        
        % Add start and end markers for clarity
        plot3(Traj_x(1) * scale, Traj_y(1) * scale, Traj_z(1), ...
            '^', 'MarkerSize', 6, 'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'k');
        plot3(Traj_x(end) * scale, Traj_y(end) * scale, Traj_z(end), ...
            's', 'MarkerSize', 6, 'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k');
    end
    
    %% Plot static target positions (for comparison)
    if target_num > 0
        x_t = zeros(1, target_num);
        y_t = zeros(1, target_num);
        z_t = zeros(1, target_num) + 2; % Slightly above ground
        
        for k = 1:target_num
            x_t(k) = TAR(k).x;
            y_t(k) = TAR(k).y;
        end
        
        % Plot static positions with smaller markers
        dot_tar = scatter3(x_t * scale, y_t * scale, z_t, 120, ...
            'pentagram', ... % Distinct marker shape
            'MarkerFaceColor', [0.85, 0.33, 0.10], ... % Orange-red
            'MarkerEdgeColor', [0.5, 0, 0], ... % Dark red edge
            'LineWidth', 1.0, ...
            'DisplayName', 'Target Position');
    else
        dot_tar = gobjects(1);
    end
    
    %% Plot static obstacle positions with improved visualization
    if obs_num > 0
        cyl_obs = gobjects(1, obs_num);
        for i = 1:obs_num
            % Create cylinder with more faces for smoother appearance
            [xo, yo, zo] = cylinder(OBS(i).r * scale, 20);
            xo = xo + OBS(i).x * scale;
            yo = yo + OBS(i).y * scale;
            zo = zo * 200;
            
            % Use gray gradient for obstacles
            temp_cyl = surf(xo, yo, zo, ...
                'FaceColor', [0.4, 0.4, 0.4], ... % Medium gray
                'FaceAlpha', 0.2, ... % More transparent
                'EdgeColor', [0.2, 0.2, 0.2], ... % Darker edges
                'EdgeAlpha', 0.3, ...
                'LineWidth', 0.5, ...
                'DisplayName', 'Obstacle');
            
            cyl_obs(i) = temp_cyl;
            
            % Add obstacle labels with better positioning
            text(OBS(i).x * scale, OBS(i).y * scale+23, 110, sprintf('Obs %d', i), ...
                'FontSize', 10, ...
                'FontWeight', 'bold', ...
                'Color', [0.2, 0.2, 0.2], ...
                'HorizontalAlignment', 'center');
        end
    else
        cyl_obs = gobjects(1);
    end
    
    %% Figure settings for academic publication
    % Set axis labels with LaTeX for professional typesetting
    xlabel('$X$ (m)', 'Interpreter', 'latex', 'FontSize', 14);
    ylabel('$Y$ (m)', 'Interpreter', 'latex', 'FontSize', 14);
    zlabel('$Z$ (m)', 'Interpreter', 'latex', 'FontSize', 14);
    

    
    % Adjust grid and box
    grid on;
    grid minor; % Add minor grid for better readability
    box on;
    
    % Set view angle for optimal 3D visualization
    % view(2); % 2D view (X-Y plane)
    view([-45,30]);  %Oblique view
    
    % Set font properties for academic papers
    set(gca, 'FontName', 'Times New Roman', 'FontSize', 12, ...
        'TickLabelInterpreter', 'latex', ...
        'LineWidth', 1.0); % Thicker axis lines
    
    % Add title if needed
    % title('UAV, Target, and Obstacle Trajectories', 'FontSize', 16, 'FontWeight', 'normal');
    
    %% Create optimized legend
    % Collect valid handles for legend
    all_handles = [];
    
    % Add UAV trajectory handles
    for k = 1:uav_num
        if isgraphics(uav_traj_handles(k))
            all_handles = [all_handles; uav_traj_handles(k)];
        end
    end
    
    % Add target trajectory handles
    for k = 1:target_num
        if isgraphics(target_traj_handles(k))
            all_handles = [all_handles; target_traj_handles(k)];
        end
    end
    
    % Add obstacle trajectory handles
    for i = 1:obs_num
        if isgraphics(obstacle_traj_handles(i))
            all_handles = [all_handles; obstacle_traj_handles(i)];
        end
    end
    
    % Add search area handles (only one per UAV)
    for k = 1:uav_num
        if isgraphics(search_area_handles(k))
            all_handles = [all_handles; search_area_handles(k)];
        end
    end
    
    % Add static target handle if exists
    % if exist('dot_tar', 'var') && isgraphics(dot_tar)
    %     all_handles = [all_handles; dot_tar];
    % end
    
    % Add static obstacle handle if exists
    if exist('cyl_obs', 'var') && any(isgraphics(cyl_obs))
        all_handles = [all_handles; cyl_obs(1)];
    end
    
    % Create legend with optimized settings
    if ~isempty(all_handles)
        legend(all_handles, 'Location', 'bestoutside', ...
            'FontSize', 10, ...
            'Interpreter', 'latex', ...
            'Box', 'on', ...
            'NumColumns', 1);
    end
    
    %% Additional visual enhancements
    % Add light for better 3D perception
    light('Position', [map.x_max, map.y_max, 200], 'Style', 'infinite');
    lighting gouraud;
    
    % Set aspect ratio for proper scaling
    daspect([1, 1, 0.3]); % Z-axis compressed for better view
    
    % Ensure tight layout
    axis tight;
    
    % Add legend for marker meanings (optional)
    if target_num > 0 || obs_num > 0
        % Create a separate text annotation for marker explanations
        marker_text = {'Marker Legend:', ...
                      'Green triangle: UAV Start', ...
                      'Red square: UAV End', ...
                      'Green pentagon: Target Start', ...
                      'Red pentagon: Target End', ...
                      'Green circle: Obstacle Start', ...
                      'Red circle: Obstacle End'};
        
        % Position text in the figure (normalized coordinates)
        text(0.02, 0.98, marker_text, ...
            'Units', 'normalized', ...
            'VerticalAlignment', 'top', ...
            'FontSize', 10, ...
            'BackgroundColor', [1, 1, 1, 0.7], ... % Semi-transparent white
            'EdgeColor', [0.5, 0.5, 0.5],'FontName','Times New Roman');
    end
    
    % Set axis properties
    xlim([map.x_min * scale, map.x_max * scale]);
    ylim([map.y_min * scale, map.y_max * scale]);

    hold off;
    
    %% Set export properties for high-quality figures
    set(gcf, 'PaperPositionMode', 'auto');
    set(gcf, 'PaperUnits', 'inches');
    set(gcf, 'PaperSize', [10, 6]); 
    
    fprintf('Figure optimized for academic publication with target and obstacle trajectories.\n');
    fprintf('For best results, export as PDF or EPS vector format.\n');
end