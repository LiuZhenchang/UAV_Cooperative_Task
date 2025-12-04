function multi_visualize(map,X_history,U_history,OBS,TAR,k,ts)
ax = axes;
%% traj
figure(1);
hold on;
grid on;
axis equal
%plot OBS&TAR
centers_OBS = [];
radius_OBS = [];
for obs_count = 1:length(OBS)
   centers_OBS = [centers_OBS; [OBS(obs_count).x OBS(obs_count).y]];
   radius_OBS = [radius_OBS OBS(obs_count).r];
end
viscircles(ax, centers_OBS, radius_OBS, 'LineWidth', 1);
hold on;
centers_TAR = [];
radius_TAR = [];
for TAR_count = 1:length(TAR)
   centers_TAR = [centers_TAR; [TAR(TAR_count).x TAR(TAR_count).y]];
   radius_TAR = [radius_TAR 20];
end
viscircles(ax, centers_TAR, radius_TAR, 'LineWidth', 1, 'Color', 'black');

%dynamic traj 
xlim([map.x_min map.x_max]);
ylim([map.y_min map.y_max]);
zlim([0 10]); 
xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
title('UAV Trajectories Animation');

num_UAVs = length(X_history);
colors = lines(num_UAVs);

h_traj = gobjects(num_UAVs, 1);
h_current = gobjects(num_UAVs, 1);
% ini
for i = 1:num_UAVs
    start_pos = X_history{i}(:,1);
    scatter3(start_pos(1), start_pos(2), start_pos(3), 10, colors(i,:), ...
             'filled', 'd');
    text(start_pos(1), start_pos(2), start_pos(3), sprintf('UAV %d', i), ...
        'FontSize', 10, 'Color', colors(i,:));

    h_traj(i) = plot3(nan, nan, nan, '-', 'Color', colors(i,:), 'LineWidth', 2);
    
    h_current(i) = plot3(nan, nan, nan, 'o', 'Color', colors(i,:), ...
                        'MarkerSize', 2, 'MarkerFaceColor', colors(i,:));
end
% animation loop
for t = 1:k
    for i = 1:num_UAVs
        traj = X_history{i};
        % update traj data
        set(h_traj(i), 'XData', traj(1,1:t), ...
                      'YData', traj(2,1:t), ...
                      'ZData', traj(3,1:t));
        
        % update current pos
        set(h_current(i), 'XData', traj(1,t), ...
                         'YData', traj(2,t), ...
                         'ZData', traj(3,t));
    end
    pause(0.1); 
end

%% control
for i=1:num_UAVs
    figure(i+1)
    a=U_history{i}(1,1:k);
    r=U_history{i}(3,1:k);
    plot(ts:ts:k*ts,a);
    hold on;
    plot(ts:ts:k*ts,r);
    legend('a','r');
    xlabel('t/s');
    grid on;
    title('control input for UAV ',i);
end

%% state
%v
for i=1:num_UAVs
    figure(i+1+num_UAVs)
    v=X_history{i}(4,1:k);
    plot(ts:ts:k*ts,v);
    hold on;
    legend('v');
    xlabel('t/s');
    grid on;
    title('other states for UAV ',i);
end
%psi
for i=1:num_UAVs
    figure(i+1+2*num_UAVs)
    psi=X_history{i}(6,1:k);
    hold on;
    plot(ts:ts:k*ts,rad2deg(psi));
    legend('psi');
    xlabel('t/s');
    grid on;
    title('other states for UAV ',i);
end

end

