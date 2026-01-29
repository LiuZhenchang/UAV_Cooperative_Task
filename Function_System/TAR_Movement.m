%*******************************************************************************************
% Function: TAR_Movement
% Description: Update target positions with random acceleration, boundary constraints, and obstacle avoidance.
%              This function simulates realistic target motion with random velocity changes,
%              boundary constraints, and obstacle avoidance behavior.
% Input:      TAR - Target structure array
% Input:      time - Time structure with step and delta fields
% Input:      map - Map structure with boundaries and grid size
% Input:      OBS - Obstacle structure array
% Output:     TAR - Updated target structure array
%*******************************************************************************************

function TAR = TAR_Movement(TAR,time,map,OBS)
[~,TAR_num]=size(TAR);

for i=1:TAR_num
    % TAR(i).vel=0;
    %% Update obstacle positions
    TAR(i).history_position(time.step,1)=TAR(i).x;
    TAR(i).history_position(time.step,2)=TAR(i).y;
    % TAR(i).yaw=TAR(i).yaw+0.1*time.delta;  % Keep constant yaw rate to make target circle
    % TAR(i).x=TAR(i).x+1*TAR(i).vel*cos(TAR(i).yaw)*time.delta;
    % TAR(i).y=TAR(i).y+1*TAR(i).vel*sin(TAR(i).yaw)*time.delta;
    
    %% Generate random target trajectory with random acceleration and direction, including obstacle avoidance and boundary constraints
    
    % % Set random seed for reproducible results
    % rng(42); % Change this number for different random trajectories

    % Random acceleration change
    max_acceleration=TAR(i).acc;
    acc_magnitude = max_acceleration * (2*rand()-1);
    acc_angle = 2*pi*rand();
    current_acc = acc_magnitude * [cos(acc_angle); sin(acc_angle)];
    
    % Limit acceleration magnitude
    if norm(current_acc) > max_acceleration
        current_acc = current_acc / norm(current_acc) * max_acceleration;
    end
    
    % Update velocity
    TAR(i).vel_current = TAR(i).vel_current + current_acc * time.delta;
    
    % Limit speed range
    max_speed=TAR(i).vel_max;
    min_speed=-TAR(i).vel_max;
    speed = norm(TAR(i).vel_current);
    if speed > max_speed
        TAR(i).vel_current = TAR(i).vel_current / speed * max_speed;
    elseif speed < min_speed
        TAR(i).vel_current = TAR(i).vel_current / speed * min_speed;
    end

    % Predict new position
    TAR(i).x = TAR(i).x + TAR(i).vel_current(1) * time.delta;
    TAR(i).y = TAR(i).y + TAR(i).vel_current(2) * time.delta;

    % Boundary constraint handling
    TAR(i).x  = min(max(TAR(i).x, map.x_min+100), map.x_max-100);
    TAR(i).y  = min(max(TAR(i).y, map.y_min+50), map.y_max-50);

    %% Obstacle avoidance handling
    avoid_direction = [0; 0];
    for i_obs = 1:size(OBS, 2)
        obs_center = [OBS(i_obs).x,OBS(i_obs).y];
        obs_radius = OBS(i_obs).r;
        
        % Calculate distance to obstacle
        new_pos=[TAR(i).x,TAR(i).y];
        dist_to_obs = norm(new_pos - obs_center);
        
        % If distance is less than safe distance (obstacle radius + buffer distance)
        if dist_to_obs < obs_radius + 10 % 10 meter buffer distance

            % Calculate avoidance direction (away from obstacle center)
            avoid_dir = (new_pos - obs_center) / dist_to_obs;
            
            % Calculate avoidance strength (closer distance, stronger avoidance)
            avoid_strength = min(1, (obs_radius + 10 - dist_to_obs) / 10);
            
            % Accumulate avoidance direction
            avoid_direction = avoid_direction + avoid_strength * avoid_dir';
        end
    end
    
    % If there is avoidance direction, adjust velocity and position
    if norm(avoid_direction) > 0
        % Normalize avoidance direction
        avoid_direction = avoid_direction / norm(avoid_direction);
        
        % Adjust velocity direction (mix original direction and avoidance direction)
        TAR(i).vel_current = 0.2 * TAR(i).vel_current + 0.8 * norm(TAR(i).vel_current) * avoid_direction;
        
        % Recalculate position (along new direction)
        new_pos = new_pos + TAR(i).vel_current' * time.delta;
        
        % Apply boundary constraints again
        TAR(i).x  = min(max(new_pos(1), map.x_min+100), map.x_max-100);
        TAR(i).y  = min(max(new_pos(2), map.y_min+50), map.y_max-80);

    end    
    % Simultaneously update target grid coordinates
    TAR(i).xg=ceil(TAR(i).x/map.grid_size);
    TAR(i).yg=ceil(TAR(i).y/map.grid_size);
end
end