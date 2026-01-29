%*****************************************************************
% Function: Creat_Kalman
% Description: Create and initialize a Kalman filter structure for target tracking.
%              This function sets up a constant velocity model Kalman filter with
%              state vector [x, y, vx, vy] and returns a structure with all necessary
%              matrices and initial values for prediction and update steps.
% Output:     kalman_filter - Kalman filter structure with initialized parameters
%*****************************************************************

function kalman_filter = Creat_Kalman()

    %% Initialize Kalman Filter (Constant Velocity Model)
    dt = 1;         % Time step (fixed frame rate)
    std_acc = 0.2;  % Acceleration noise (process uncertainty)
    std_meas = 2;   % Position measurement noise (pixel error)
    
    % State vector: [x, y, vx, vy]
    initial_state = [NaN; NaN; 0; 0];
    
    % State transition matrix (4x4)
    F = [1 0 dt 0;
         0 1 0 dt;
         0 0 1 0;
         0 0 0 1];
    
    % Measurement matrix (2x4, observes x,y only)
    H = [1 0 0 0;
         0 1 0 0];
    
    % Process noise covariance (Q)
    Q = std_acc^2 * [dt^4/4 0 dt^3/2 0;
                    0 dt^4/4 0 dt^3/2;
                    dt^3/2 0 dt^2 0;
                    0 dt^3/2 0 dt^2];
    
    % Measurement noise covariance (R)
    R = std_meas^2 * eye(2);
    
    % Initial estimation error covariance
    P = 10 * eye(4);
    
    % Initialize Kalman filter struct
    kalman_filter = struct(...
        'x', initial_state, ...    
        'F', F, ...               
        'H', H, ...               
        'Q', Q, ...               
        'R', R, ...              
        'P', P ...                
    );
end