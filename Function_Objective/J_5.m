%*******************************************************************************************
% Function: J_5
% Description: Using the artificial potential field method to calculate the value of potential function
%              between UAVs to maintain communication and collaboration during target search.
%              This function encourages UAVs to stay within communication range and operate
%              in high probability areas to improve search efficiency.
% Input:      uav - UAV structure containing UAV information and teammate data
% Input:      position_series - Predictive position sequence
% Output:     APF_value - Value of artificial potential field
%*******************************************************************************************

function APF_value = J_5(uav,position_series)
[pt_num,~]=size(position_series);                                   % Obtain predictive sequence length
[uav_num,~]=size(uav.teammates);                                    % Obtain UAVs number
d_max=uav.com_distance;  % Communication radius (meters)
d_max_seek=50;  % Field of view radius (meters)
APF_value=1;  % J_5 maximum value is 0.9
field_value=0;
flag_trig=0;
for i=1:pt_num
    x_p=uav.map_x_min+...
        position_series(i,1)*uav.map_grid_size-...
        0.5*uav.map_grid_size;
    y_p=uav.map_y_min+...
        position_series(i,2)*uav.map_grid_size-...
        0.5*uav.map_grid_size;
    mate_num=0;                                                     % Initialize the number of wingmen
    for j=1:uav_num
        % If the index is not 0, the teammate information is valid
        if uav.teammates(j,1)~=0
            mate_num=mate_num+1;                                    % Count the number of wingmen
            x_tm=uav.teammates(j,2);                                % Obtain the x-coordinate of the wingman's position
            y_tm=uav.teammates(j,3);                                % Obtain the y-coordinate of the wingman's position
            d=sqrt((x_p-x_tm)^2+(y_p-y_tm)^2);                      % Calculate the distance between the predicted position and the wingman
            if d<d_max && uav.teammates(j,4)~=0 && d>0.8*d_max
                if position_series(i,1)>320 || position_series(i,2)>160 || position_series(i,1)<1 || position_series(i,2)<1  % Out of range, apply penalty
                    break
                end
                % disp([position_series(i,1),position_series(i,2)])
                if uav.proba(position_series(i,1),position_series(i,2))>0.5
                    field_value=field_value+abs(d-0.8*d_max);  % Stay within communication distance, exchange search information in real time, improve search efficiency
                    flag_trig=1;
                end
            end
        end
    end
end
if flag_trig==1
    APF_value=field_value/pt_num;
end
end


