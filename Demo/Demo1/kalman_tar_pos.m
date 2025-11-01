function kalman_filter = kalman_tar_pos(kalman_filter,z)

    %% Generate simulated cell trajectory (Replace with real data in practice)
    % meas_traj = generate_cell_data(50); 
    
    %% Kalman Filter Main Loop
    % for k = 1:size(meas_traj,1)
        
        % ---- Prediction ----
        kalman_filter = predict(kalman_filter);
    
        % ---- Update ----
        kalman_filter = update(kalman_filter, z);
    
        % % Store results
        % estimated_traj(k,:) = kalman_filter.x(1:2)';
    % end
end

%% Nested Functions --------------------------------------------------------
function kf = predict(kf)
    % Predict state
    kf.x = kf.F * kf.x;
    % Predict covariance
    kf.P = kf.F * kf.P * kf.F' + kf.Q;
end

function kf = update(kf, z)
    % Compute Kalman gain
    S = kf.H * kf.P * kf.H' + kf.R;
    K = (kf.P * kf.H') / S;
    
    % Update state
    kf.x = kf.x + K * (z - kf.H*kf.x);
    
    % Update covariance 
    I = eye(size(kf.P));
    kf.P = (I - K*kf.H) * kf.P;
end

% function meas_traj = generate_cell_data(n_frames)
%     dt = 1;
%     true_speed = [0.5; 0.8]; % [vx; vy] (px/frame)
% 
%     % Generate ground-truth trajectory (constant velocity + noise)
%     meas_traj = zeros(n_frames, 2);
%     meas_traj(1,:) = [10, 20]; % Start position
%     for k = 2:n_frames
%         meas_traj(k,:) = meas_traj(k-1,:) + true_speed'*dt + randn(1,2);
%     end
% end

%% Visualization
% figure;
% hold on;
% plot(meas_traj(:,1), meas_traj(:,2), 'r--o');                   % 观测位置
% hold on
% plot(estimated_traj(:,1), estimated_traj(:,2), 'b--o');        % Kalman估计
% legend('Real trajectory', 'Estimated trajectory');
% xlabel('X'); ylabel('Y');
% axis equal;
