%*******************************************************************************************
% Discription:  Using the artificial potential field method to calculate the value of potential function
%               between UAVs as a partial result of the objective function
% input:        uav                     UAV structure
% input:        position_series         Predictive position sequence
% output:       APF_value               Value of artificial potential field
%*******************************************************************************************
function trig_flag = J_C_trig(uav)
trig_flag=false;                      
[uav_num,~]=size(uav.teammates);                                    % Obtain UAVs number
d_max=uav.APF_distance;                                             % effective range of artificial potential field
mate_num=0;                                                     % Initialize the number of wingmen
x_p=uav.x;
y_p=uav.y;
for j=1:uav_num
    % If the index is not 0, the teammate information is valid
    if uav.teammates(j,1)~=0                
        mate_num=mate_num+1;                                    % Count the number of wingmen
        x_tm=uav.teammates(j,2);                                % Obtain the x-coordinate of the wingman's position
        y_tm=uav.teammates(j,3);                                % Obtain the y-coordinate of the wingman's position
        d=sqrt((x_p-x_tm)^2+(y_p-y_tm)^2);                      % Calculate the distance between the predicted position and the wingman
        if d<d_max
            trig_flag=true;
            return;
        end
    end
end

end


