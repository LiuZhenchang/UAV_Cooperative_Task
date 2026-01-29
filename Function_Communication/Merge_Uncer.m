%********************************************************************
% Function: Merge_Uncer
% Description: Merge environment uncertainty maps from two UAVs by taking the minimum
%              uncertainty value at each grid cell. This conservative approach assumes
%              that the lower uncertainty value represents more reliable information.
% Input:      uncer1 - Environment uncertainty map from UAV1 (self)
% Input:      uncer2 - Environment uncertainty map from UAV2 (source of information)
% Output:     uncer_m - Merged environment uncertainty map
%********************************************************************
function uncer_m = Merge_Uncer(uncer1,uncer2)
[x_num,y_num]=size(uncer1);
uncer_m=zeros(x_num,y_num);
for i=1:x_num
    for j=1:y_num
        % Take the minimum uncertainty value within each UAV's grid during merging
        uncer_m(i,j)=min(uncer1(i,j),uncer2(i,j));
    end
end
end