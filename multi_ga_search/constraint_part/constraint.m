%**********************************************************************************************************************************
% Discription:state constraint def in ga constraint
% Author: laotoudadianhua22
%**********************************************************************************************************************************
function [c, ceq] = constraint(U, x0, N, ts,...
    x_min, x_max, y_min, y_max, z_min, z_max,...
    v_min, v_max, theta_min, theta_max, psi_min, psi_max)
    
    X = x0;
    c = zeros(12*N,1); 
    
    for i = 1:N
        u = U(3*(i-1)+1 : 3*i);
        
        dx = systemDynamics(X, u');
        X = X + dx * ts;
        
        % state
        idx = 12*(i-1)+1 : 12*i;
        c(idx) = [X(1)-x_max;  x_min-X(1);    % X约束
                 X(2)-y_max;  y_min-X(2);    % Y约束
                 X(3)-z_max;  z_min-X(3);    % Z约束
                 X(4)-v_max;  v_min-X(4);    % V约束
                 X(5)-theta_max; theta_min-X(5); % Theta约束
                 X(6)-psi_max;   psi_min-X(6)];  % Psi约束
    end
    ceq = [];
end