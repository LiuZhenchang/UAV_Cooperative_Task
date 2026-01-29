%************************************************************************************************
% Function: Merge_Search_Info_new
% Description: Update the search information of the UAV itself based on the communication content
%              from another UAV. This function merges target existence probability and uncertainty
%              maps from a neighboring UAV within a region defined by the neighbor's recent search
%              history, improving collaborative search efficiency.
% Input:      uav1 - UAV structure (receiving UAV)
% Input:      uav2 - UAV structure (source UAV providing information)
% Output:     uav1 - Updated UAV structure with merged search information
%************************************************************************************************

function uav1 = Merge_Search_Info_new(uav1,uav2)

if size(uav2.search_state_history,1)<1
    return;
end
if size(uav2.search_state_history,1)<10
    x_min=max(min(uav2.search_state_history(1:end,1))-50,uav2.map_x_min+0.1);  % The N most recent steps
    x_max=min(max(uav2.search_state_history(1:end,1))+50,uav2.map_x_max);
    y_min=max(min(uav2.search_state_history(1:end,2))-50,uav2.map_y_min+0.1);
    y_max=min(max(uav2.search_state_history(1:end,2))+50,uav2.map_y_max);
else
    x_min=max(min(uav2.search_state_history(end-9:end,1))-50,uav2.map_x_min+0.1);  % The N most recent steps
    x_max=min(max(uav2.search_state_history(end-9:end,1))+50,uav2.map_x_max);
    y_min=max(min(uav2.search_state_history(end-9:end,2))-50,uav2.map_y_min+0.1);  % +0.1 to consider 0
    y_max=min(max(uav2.search_state_history(end-9:end,2))+50,uav2.map_y_max);
end

% Convert to grid positions
x_min=ceil(x_min/uav2.map_grid_size);
x_max=ceil(x_max/uav2.map_grid_size);
y_min=ceil(y_min/uav2.map_grid_size);
y_max=ceil(y_max/uav2.map_grid_size);


for i=x_min:x_max  % Update target existence probability map
    for j=y_min:y_max
        w_uncer_1=1.01-uav1.uncer(i,j);
        w_uncer_2=1.01-uav2.uncer(i,j);
        sum_uncer=w_uncer_1+w_uncer_2;
        w_uncer_1=w_uncer_1/sum_uncer;
        w_uncer_2=w_uncer_2/sum_uncer;
        uav1.proba(i,j)=w_uncer_1*uav1.proba(i,j)+w_uncer_2*uav2.proba(i,j);
        if uav1.proba(i,j)>uav1.max_proba
            uav1.max_proba=uav1.proba(i,j);
        end
    end
end

for i=x_min:x_max  % Update uncertainty map
    for j=y_min:y_max
        uav1.uncer(i,j)=min(uav1.uncer(i,j),uav2.uncer(i,j));
    end
end

end