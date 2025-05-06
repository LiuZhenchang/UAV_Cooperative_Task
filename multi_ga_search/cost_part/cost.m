%**********************************************************************************************************************************
% Discription:search cost def(obs avoidance& tar found included)
% Author: laotoudadianhua22
%**********************************************************************************************************************************
function J = cost(U, x0, N, ts,UAV_Coordinate,OBS,X_history,map)
    X = x0;
    uav=UAV_Coordinate(1);
    state_series=[];
    for i = 1:N
        u = U(3*(i-1)+1 : 3*i);
        dx = systemDynamics(X, u');
        X = X + dx * ts;
        state_series=[state_series X];
    end
    position_series=floor(state_series(1:2,:)/4)+1;   
    yaw_series=state_series(6,:);
    % detect_table=Detect_Cover_Grid(uav,position_series,yaw_series);
    % [JA1,JA2]=J_A(detect_table);                            
    % JC=J_C(uav,position_series);
    JD=J_D(uav,state_series,OBS);
    JE=J_E(X_history,state_series,map);
    % J= -0.6400*JA1-0.0480*JA2-6*JC+JD-1.2*JE;
    J= JD-1.2*JE;
end