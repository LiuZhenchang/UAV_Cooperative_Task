%*****************************************************************
% Discription:  Draw UAV trajectories and searched areas (MODIFIED)
%               Plots elliptical projections with visible boundaries
%               and uses updated variable names.
% input:        map                 Map structure
% input:        GS                  Ground station information
% input:        UAV                 UAVs structure array (expects .search_state_history & .search_ellipse_history)
% input:        TAR                 Targets structure array
% input:        OBS                 obstacles structure array
% output:       f                   Figure handle
%*****************************************************************
function f = Plot_UAV_Trajectory(map,GS,UAV,TAR,OBS)
%% Initialize figure
f = figure('name','UAV Trajectory and Projection Area');
set(gcf,'unit','inches','position',[0,0,15,6]);
grid on; hold on;
[~,uav_num] = size(UAV);
scale = 1;

% Define colors for UAVs
uav_colors = [0, 1, 1;   % 'c' for UAV1
              1, 1, 0;   % 'y' for UAV2
              0, 1, 0;   % 'g' for UAV3
              1, 0, 1;   % 'm' for UAV4
              0, 0, 1;   % 'b' for UAV5
              1, 0, 0];  % 'r' for UAV5

%% Plot UAV Elliptical Projections
dot_cover_handles = gobjects(uav_num,1);
for k = 1:uav_num
    if isempty(UAV(k).search_state_history) || isempty(UAV(k).search_ellipse_history)
        continue;
    end
    num_steps = size(UAV(k).search_state_history, 1);
    for n = 1:num_steps
        a = UAV(k).search_ellipse_history(n,1);
        b = UAV(k).search_ellipse_history(n,2);
        xc = UAV(k).search_state_history(n,1);
        yc = UAV(k).search_state_history(n,2);
        rotation_angle = UAV(k).search_state_history(n,8);
        t_ellipse = linspace(0, 2*pi, 100);
        x_ellipse = xc + a*cos(t_ellipse)*cos(rotation_angle) - b*sin(t_ellipse)*sin(rotation_angle);
        y_ellipse = yc + a*cos(t_ellipse)*sin(rotation_angle) + b*sin(t_ellipse)*cos(rotation_angle);
        h = patch(x_ellipse*scale, y_ellipse*scale, uav_colors(k,:), ...
            'FaceAlpha', 0.25, 'EdgeColor', uav_colors(k,:), ...
            'DisplayName', sprintf('UAV%d Search Area', k));  % 设置 DisplayName
        if n == 1
            dot_cover_handles(k) = h;
        end
    end
end

%% Plot target positions
[~,target_num] = size(TAR);
x_t = zeros(1,target_num);
y_t = zeros(1,target_num);
z_t = zeros(1,target_num) + 3;
for k = 1:target_num
    x_t(k) = TAR(k).x;
    y_t(k) = TAR(k).y;
end
dot_tar = scatter3(x_t*scale, y_t*scale, z_t, 100, 'd', ...
    'MarkerFaceColor','r','MarkerEdgeColor','k', ...
    'DisplayName','Target');

%% Plot obstacle positions
[~,obs_num] = size(OBS);
cyl_obs = gobjects(1,1);
for i = 1:obs_num
    [xo,yo,zo] = cylinder(OBS(i).r*scale);
    xo = xo + OBS(i).x*scale;
    yo = yo + OBS(i).y*scale;
    zo = zo * 100;
    temp_cyl = surf(xo,yo,zo, 'FaceColor',[0.5 0.5 0.5], ...
        'FaceAlpha',0.1,'EdgeColor','k', ...
        'DisplayName','Obstacle');
    if i == 1
        cyl_obs = temp_cyl;
    end
    text(OBS(i).x*scale, OBS(i).y*scale, 110, sprintf('%d',i), ...
        'FontSize',12, 'Color','k');
end

%% Plot UAV trajectories (新增部分)
traj_handles = gobjects(uav_num,1);
for k = 1:uav_num
    if isempty(UAV(k).search_state_history)
        continue;
    end
    Traj_x = UAV(k).search_state_history(:,1);
    Traj_y = UAV(k).search_state_history(:,2);
    Traj_z = UAV(k).search_state_history(:,3);
    % 保存句柄并设置 DisplayName
    traj_handles(k) = plot3(Traj_x*scale, Traj_y*scale, Traj_z, '-', ...
        'Color', uav_colors(k,:), 'LineWidth', 2, ...
        'DisplayName', sprintf('UAV%d Trajectory', k));
end

%% Figure settings
xlabel('$X/m$','Interpreter','latex');
ylabel('$Y/m$','Interpreter','latex');
zlabel('$Z/m$','Interpreter','latex');
set(gca,'FontName','Times New Roman','FontSize',16);
xlim([map.x_min*scale, map.x_max*scale]);
ylim([map.y_min*scale, map.y_max*scale]);
view([30,80]);
box on; grid on;

%% 自动图例
% 只收集有效句柄
all_handles = [traj_handles; dot_cover_handles; dot_tar; cyl_obs];
valid = isgraphics(all_handles);
legend(all_handles(valid), 'Location','eastoutside', ...
    'FontSize',16, 'NumColumns',1);

end
