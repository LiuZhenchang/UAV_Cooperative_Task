%*******************************************************************************************
% Function: kalman_tar_pos
% Description: Perform Kalman filter prediction and update steps for target position estimation.
%              This function implements a standard Kalman filter with prediction and update phases
%              to estimate target state (position and velocity) from noisy measurements.
% Input:      kalman_filter - Kalman filter structure containing state (x), covariance (P), 
%                             transition matrix (F), process noise (Q), measurement matrix (H), 
%                             and measurement noise (R)
% Input:      z - Measurement vector (observed target position)
% Output:     kalman_filter - Updated Kalman filter structure with new state estimate
%*******************************************************************************************

function kalman_filter = kalman_tar_pos(kalman_filter,z)
        
        % ---- Prediction ----
        kalman_filter = predict(kalman_filter);
    
        % ---- Update ----
        kalman_filter = update(kalman_filter, z);   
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