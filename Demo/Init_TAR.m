%*****************************************************************
% Discription:  Initialize targets
% input:        UAV                 UAVs structure array
% input:        map                 Map structure
%*****************************************************************

function TAR=Init_TAR(TAR,map)
TAR(1).x=350*2;                                 % Set initial x-coordinate
TAR(1).y=50*2;                                 % Set initial y-coordinate
TAR(1).xg=ceil(TAR(1).x/map.grid_size);         % Calculate grid x-coordinate
TAR(1).yg=ceil(TAR(1).y/map.grid_size);         % Calculate grid y-coordinate
TAR(1).vel_max=6;                               % Set initial velocity
TAR(1).vel_current=[4;4];
TAR(1).yaw=0;                                   % Set initial yaw angle

TAR(2).x=700*2;
TAR(2).y=250*2;
TAR(2).xg=ceil(TAR(2).x/map.grid_size);   
TAR(2).yg=ceil(TAR(2).y/map.grid_size);   
TAR(2).vel_max=12;
TAR(2).vel_current=[6;6];
TAR(2).yaw=pi;  

TAR(3).x=100*2;
TAR(3).y=200*2;
TAR(3).xg=ceil(TAR(3).x/map.grid_size);   
TAR(3).yg=ceil(TAR(3).y/map.grid_size);   
TAR(3).vel_max=18;
TAR(3).vel_current=[5;10];
TAR(3).yaw=0;    
   
for i =1:length(TAR)
     TAR(i).id=i;
end
end