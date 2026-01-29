%*******************************************************************************************
% Discription:  Update the track information matrix based on the current track results
% input:        uav                 UAV structure
% input:        time                time structure
% input:        tar_find            Discovered target Information
% output:       uav                 UAVs structure
%*******************************************************************************************

function uav = Update_Track_Self(uav,time)
%% Update the current search information to the search_delf matrix
uav.search_self(uav.search_num,1)=time.step;  
uav.search_self(uav.search_num,2)=uav.xsg;
uav.search_self(uav.search_num,3)=uav.ysg;
uav.search_self(uav.search_num,4)=uav.yaw;

%% Update self search information in the search_comop matrix
uav.search_coop(uav.search_num,4*(uav.index-1)+1)=time.step;
uav.search_coop(uav.search_num,4*(uav.index-1)+2)=uav.xsg;
uav.search_coop(uav.search_num,4*(uav.index-1)+3)=uav.ysg;
uav.search_coop(uav.search_num,4*(uav.index-1)+4)=uav.yaw;


