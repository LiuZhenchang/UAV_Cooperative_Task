%*****************************************************************
% Discription:  Under the constraint of communication range, 
%               achieve mutual communication function between UAVs
% input:        i                   Current UAV index
% input:        uav                 UAV structure
% input:        UAV                 UAVs structure array
% putput:       uav                 UAV structure
%*****************************************************************

function uav=Com_UAV_track(i,uav,UAV)

[~,uav_num]=size(UAV);                                      % Obtain UAVs number
[target_num,~]=size(uav.target_info);
member=0;                                                   % UAVs number within communication range
for n=1:uav_num
    if n==i
        continue;                                           % n=i repersents self
    end
    d=sqrt((UAV(i).x-UAV(n).x)^2+(UAV(i).y-UAV(n).y)^2);    % Calculate the distance between UAVs

    %% Information transmission begins when the distance between UAVs is less than the communication range
    if d<UAV(n).com_distance
        member=member+1;
        uav.teammates(member,1)=n;                          % Recored the teammate index
        uav.teammates(member,2)=UAV(n).x;                   % Recored the teammate's x-coordinate
        uav.teammates(member,3)=UAV(n).y;                   % Recored the teammate's y-coordinate
        uav.teammates(member,4)=UAV(n).TAR_id;
        [uav,update_info]=Update_Search_Coop(uav,UAV(n));
        uav=Merge_Search_Info_new(uav,UAV(n));   %两张地图信息融合
       % for j=1:target_num
       %      uav.target_info(j,4)=(uav.target_info(j,4)|UAV(n).target_info(j,4));
       % end
    end
end
end

