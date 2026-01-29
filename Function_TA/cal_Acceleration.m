%*******************************************************************************************
% Function: cal_Acceleration
% Description: Calculate acceleration using central difference method from UAV position data.
%              Computes velocity and acceleration vectors (2D) and their magnitudes.
% Input:      position - N×2 matrix containing UAV position data [x, y]
% Output:     acceleration - N×2 matrix, acceleration vectors [ax, ay]
% Output:     acceleration_magnitude - N×1 vector, magnitude of acceleration
% Output:     vel - N×2 matrix, velocity vectors [vx, vy]
% Output:     vel_magnitude - N×1 vector, magnitude of velocity
%*******************************************************************************************

function [acceleration, acceleration_magnitude,vel,vel_magnitude] = cal_Acceleration(position)
    
    % Check input data
    if size(position, 2) ~= 2
        error('Position data should be N×2 matrix [x, y]');
    end
    
    % if length(time) ~= size(position, 1)
    %     error('Time vector length should match number of rows in position data');
    % end
    
    n = size(position, 1);
    acceleration = zeros(n, 2);
    vel = zeros(n, 2);
    delta=1;
    % Process boundary points - use forward/backward difference
    if n > 1
        % First point: forward difference
        dt1 = delta;  %time(2) - time(1);
        if dt1 > 0
            velocity1 = (position(2, :) - position(1, :)) / dt1;
            acceleration(1, :) = velocity1 / dt1; % Approximate acceleration
            vel(1, :) = velocity1; % Approximate velocity
        end
        
        % Last point: backward difference
        dt_end = delta;  %time(end) - time(end-1);
        if dt_end > 0
            velocity_end = (position(end, :) - position(end-1, :)) / dt_end;
            acceleration(end, :) = velocity_end / dt_end; % Approximate acceleration
            vel(end, :) = velocity_end; % Approximate velocity
        end
    end
    
    % Intermediate points use central difference method
    for i = 2:n-1
        dt_prev = delta;  %time(i) - time(i-1);
        dt_next = delta;  %time(i+1) - time(i);
        
        % Ensure time intervals are valid
        if dt_prev <= 0 || dt_next <= 0
            acceleration(i, :) = [0, 0, 0];
            continue;
        end
        
        % Calculate velocity
        vel_prev = (position(i, :) - position(i-1, :)) / dt_prev;
        vel_next = (position(i+1, :) - position(i, :)) / dt_next;
        
        % Central difference calculation of acceleration
        dt_center = delta/2;  %(time(i+1) - time(i-1)) / 2;
        acceleration(i, :) = (vel_next - vel_prev) / dt_center;
        vel(i, :) = (position(i+1, :) - position(i-1, :)) / (dt_next+dt_prev);
    end
    
    % Calculate acceleration magnitude
    acceleration_magnitude = sqrt(sum(acceleration.^2, 2));
    % Calculate velocity magnitude
    vel_magnitude = sqrt(sum(vel.^2, 2));
end