%*******************************************************************************************
% Function: Search_Grid
% Description: Simulate UAV search process in current field of view (FOV) grids, update environmental
%              uncertainty, target existence probabilities, and detect targets. This function handles
%              probabilistic target detection with true positive and false alarm rates.
% Input:      uav - UAV structure containing position, sensor characteristics, and environmental maps
% Input:      TAR - Target structure array containing target information
% Output:     uav - Updated UAV structure with modified uncertainty and probability maps
% Output:     tar_find - Matrix of discovered target information [target_index, x_grid, y_grid]
%*******************************************************************************************

function [uav,tar_find] = Search_Grid(uav,TAR)
[~,tar_num]=size(TAR);
tar_find=zeros(10,3);                                       % Initialize the discovered target information
tar_count=0;                                                % Initialize the number of discovered targets
uav.xs=uav.x;                                               % Record the x-coordinate of the UAV
uav.ys=uav.y;                                               % Record the y-coordinate of the UAV
uav.xsg=uav.xg;                                             % Record the UAV x-position in grid coordinate
uav.ysg=uav.yg;                                             % Record the UAV y-position in grid coordinate
[cover_grid,cover_num]=Seeker_Original(uav);                % Obtain grids covered by FOV

uav.uncer=uav.uncer+0.005;  % All grid uncertainty automatically increases
uav.uncer(uav.uncer>1)=1;  % Upper limit restricted to 1


for i=1:cover_num  % Reconnoitered grid uncertainty reduced by half
    xg=cover_grid(i,1);                                     % Get current covered grid x-coordinate
    yg=cover_grid(i,2);                                     % Get current covered grid y-coordinate
    uav.uncer(xg,yg)=0.5*uav.uncer(xg,yg);                  % Update environment uncertainty of grid
    uav.obser(xg,yg)=uav.obser(xg,yg)+1;                    % Update observation status of grid
    
    % Check if there is a target in the grid
    for j=1:tar_num
        tar_flag=0;                                         % 0 has no target, 1 has a target
        tar_grid_x=TAR(j).xg;                               % Calculate target x-position in grid coordinate
        tar_grid_y=TAR(j).yg;                               % Calculate target y-position in grid coordinate
        if tar_grid_x==xg&&tar_grid_y==yg
            tar_flag=1;
            tar_count=tar_count+1;                          % Update discovered target number
            uav.monitor_time=uav.monitor_time+1;            % Update the total monitoring time of the UAV on the target
            break
        end
    end
    
     pd=uav.seeker_pd;
     pf=uav.seeker_pf;
    
    if tar_flag
        if rand<pd                                          % There is a target and it has been detected
            uav.proba(xg,yg)=Update_Probability(...         % Update target existence probability 
                uav.proba,xg,yg,pd,pf,1);
                tar_find(tar_count,1)=j;                    % Record target index  
                tar_find(tar_count,2)=xg;                   % Record target x-position in grid coordinate
                tar_find(tar_count,3)=yg;                   % Record target y-position in grid coordinate
        else                                                % There is a target that has not been detected
            uav.proba(xg,yg)=Update_Probability(...         % Update target existence probability 
                uav.proba,xg,yg,pd,pf,0);
        end
    else
        if rand<pf                                          % No target, but false alarmed
            uav.proba(xg,yg)=Update_Probability(...         % Update target existence probability 
                uav.proba,xg,yg,pd,pf,1);
        else                                                % No target, no target detected
            uav.proba(xg,yg)=Update_Probability(...         % Update target existence probability 
                uav.proba,xg,yg,pd,pf,0);
        end
    end

    if uav.proba(xg,yg)>uav.max_proba
        uav.max_proba=uav.proba(xg,yg);
    end
    
end
end