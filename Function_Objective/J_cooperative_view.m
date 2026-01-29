%*******************************************************************************************
% Function: J_cooperative_view
% Description: Calculate cooperative viewing angle cost for multiple UAVs tracking the same target.
%              This function optimizes the angular distribution between UAVs to maintain optimal
%              observation angles and avoid overlapping or insufficient coverage of the target.
% Input:      uav - Current UAV structure
% Input:      UAV - Array of all UAV structures
% Input:      xy_series - Predicted position series of current UAV (N×2 matrix, each row is [x,y])
% Input:      tar_pred - Target prediction structure with xpred and ypred fields (vectors of length N)
% Input:      N - Prediction horizon (number of steps)
% Output:     J_co_view - Cooperative viewing angle cost
%*******************************************************************************************

function J_co_view = J_cooperative_view(uav,UAV,xy_series,tar_pred,N)
J_co_view=0;
teammate_count=[];
for i=1:size(UAV,2)
    if uav.TAR_id==UAV(i).TAR_id && uav.TAR_id~=0
        teammate_count=[teammate_count,i];
        for k=1:N
            teammate_view(i,k)=atan2(UAV(i).y-tar_pred.ypred(k),UAV(i).x-tar_pred.xpred(k));
        end
    end
end

for k=1:N
    uav_view(k)=atan2(xy_series(k,2)-tar_pred.ypred(k),xy_series(k,1)-tar_pred.xpred(k));
    for j=1:size(teammate_count,2)
        diff_view(k,teammate_count(j))=abs(uav_view(k)-teammate_view(teammate_count(j),k));
        if diff_view(k,teammate_count(j))-pi/3<0
            J_co_view=J_co_view+(diff_view(k,teammate_count(j))-pi/4)^2;  % Angle difference greater than 45 degrees
        end
    end
end


end