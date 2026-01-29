%*****************************************************************
% Discription:  calculate distance between UAV and TAR
% input:        uav                  UAV structure
% input         tar                  TAR structure
% output:       distance_matrix      distance matrix between UAV and TAR
% Date:         20250405
% Author:       panyonghao
%*****************************************************************
function distance_matrix = GetDistance(uav,tar)
[~,num_of_uav]=size(uav);
[~,num_of_tar]=size(tar);
distance_matrix=zeros(num_of_uav,num_of_tar);
for i=1:num_of_uav
    for j=1:num_of_tar
        distance_matrix(i,j)=sqrt((uav(i).x-tar(j).x)^2+(uav(i).y-tar(j).y)^2);
    end
end
end

