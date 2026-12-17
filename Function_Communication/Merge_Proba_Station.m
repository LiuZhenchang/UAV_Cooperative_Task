%***************************************************************************
% Discription:  Merging the target existance probability of UAV
% input:        uav1                UAV structure
% input:        proba               Target existance probability matrix
% input:        uncer               Uncertainty matrix
% output:       proba               Merged target existance probability matrix
%***************************************************************************

function proba = Merge_Proba_Station(proba,uav,uncer)


if size(uav.search_state_history,1)<1
    return;
end
if size(uav.search_state_history,1)<10
    x_min=max(min(uav.search_state_history(1:end,1))-50,uav.map_x_min+0.1);  %The N most recent steps
    x_max=min(max(uav.search_state_history(1:end,1))+50,uav.map_x_max);
    y_min=max(min(uav.search_state_history(1:end,2))-50,uav.map_y_min+0.1);
    y_max=min(max(uav.search_state_history(1:end,2))+50,uav.map_y_max);
else
    x_min=max(min(uav.search_state_history(end-9:end,1))-50,uav.map_x_min+0.1);  %The N most recent steps
    x_max=min(max(uav.search_state_history(end-9:end,1))+50,uav.map_x_max);
    y_min=max(min(uav.search_state_history(end-9:end,2))-50,uav.map_y_min+0.1);  %+0.1 to consider 0
    y_max=min(max(uav.search_state_history(end-9:end,2))+50,uav.map_y_max);
end

%to be grid positions
x_min=ceil(x_min/uav.map_grid_size);
x_max=ceil(x_max/uav.map_grid_size);
y_min=ceil(y_min/uav.map_grid_size);
y_max=ceil(y_max/uav.map_grid_size);


for i=x_min:x_max  %update target existence probability map
    for j=y_min:y_max
        w_uncer_1=1.01-uncer(i,j);
        w_uncer_2=1.01-uav.uncer(i,j);
        sum_uncer=w_uncer_1+w_uncer_2;
        w_uncer_1=w_uncer_1/sum_uncer;
        w_uncer_2=w_uncer_2/sum_uncer;
        proba(i,j)=w_uncer_1*proba(i,j)+w_uncer_2*uav.proba(i,j);
    end
end

