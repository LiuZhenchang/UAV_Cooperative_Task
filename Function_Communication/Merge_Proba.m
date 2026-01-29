%***************************************************************************
% Function: Merge_Proba
% Description: Merge target existence probability from another UAV by combining
%              field of view coverage information. This function integrates
%              non-overlapping areas from a neighboring UAV's probability map
%              into the current UAV's probability map to improve collective
%              target detection and tracking capabilities.
% Input:      uav1 - UAV structure (self)
% Input:      uav2 - UAV structure (source of information)
% Output:     proba - Merged target existence probability matrix
%***************************************************************************

function proba = Merge_Proba(uav1,uav2)

[cover_grid1,cover_num1]=Seeker(uav1);                          % Obtain the grids covered by the FOV of uav1
[cover_grid2,cover_num2]=Seeker(uav2);                          % Obtain the grids covered by the FOV of uav2


for i=1:cover_num1
    for j=1:cover_num2
        if cover_grid1(i,1)==cover_grid2(j,1)&&...
                cover_grid1(i,2)==cover_grid2(j,2)
            cover_grid2(j,1)=-1;
            cover_grid2(j,2)=-1;
        end        
    end    
end
% Initialize the target probability matrix with the current UAV information
proba=uav1.proba;
for i=1:cover_num2
    if cover_grid2(i,1)>0&&cover_grid2(i,2)>0                   % Determine non overlapping areas
        xg=cover_grid2(i,1);                                    % Obtain the x-direction position of the grid
        yg=cover_grid2(i,2);                                    % Obtain the y-direction position of the grid
        proba(xg,yg)=uav2.proba(xg,yg);                         % Integrate the target existence probability of UAV2 in UAV1
    end   
end
end