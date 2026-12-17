%*****************************************************************
% Discription:  UAVs transmit search information to ground station
% input:        time                time structure
% input:        uav                 UAV structure
% input:        GS                  Ground station information
% putput:       GS                  Ground station information
%*****************************************************************

function GS=Com_Station(time,UAV,GS)
GS.search_count=GS.search_count+1;                     
[~,UAV_num]=size(UAV);

% Ground station starts to receive search information
if GS.search_count*time.delta>GS.search_interval
    GS.search_num=GS.search_num+1;
    GS.uncertainty=ones(320,160);
    for i=1:UAV_num
        if UAV(i).task==1
            GS.observation=GS.observation+UAV(i).obser;         % Update observation information matrix
            GS.uncertainty=...
                Merge_Uncer(GS.uncertainty,UAV(i).uncer);       % Update environment uncertainty matrix
            GS.probability=...
                Merge_Proba_Station(GS.probability,UAV(i),GS.uncertainty);     % Update target existance probability matrix0
            GS.search_grid(i,1,GS.search_num)=UAV(i).xs;
            GS.search_grid(i,2,GS.search_num)=UAV(i).ys;
            GS.search_grid(i,3,GS.search_num)=UAV(i).z;
            GS.search_yaw(i,GS.search_num)=UAV(i).yaw;
            [cover_grid,cover_num]=Seeker_Center_Ellipse(UAV(i));
            GS.cover_num(GS.search_num,i)=cover_num;
            GS.cover_grid{GS.search_num, i} = cover_grid;
        end
    end
    GS.proba(:,:,GS.search_num)=GS.probability;                 % Save current existance probability matrix
    GS.uncer(:,:,GS.search_num)=GS.uncertainty;                 % Save current environment uncertainty matrix
    GS.obser(:,:,GS.search_num)=GS.observation;                 % Save current target existance probability matrix
    GS.search_stamp(GS.search_num,1)=time.step;                 % Save current timestamp
    GS.search_count=1;
end

% Save UAVs' path in ground station 
for i=1:UAV_num
    GS.UAV_path(i,1,time.step)=UAV(i).x;
    GS.UAV_path(i,2,time.step)=UAV(i).y;
    GS.UAV_path(i,3,time.step)=UAV(i).z;
    GS.obj_data(:,:,GS.search_num,i)=UAV(i).obj_data;
end
end

