%**********************************************************************************
% Discription:  Generate state sequence according to action sequence
% input:        uav                     UAV structure
% input:        individual              Action sequence
% output:       position_series         State sequence(xyz gird coordinates)
% output:       yaw_series              Yaw sequence
% output:       flag                    Exceed boundary flag
% output:       xyz                     State sequence(xyz real coordinates)
% output:       v_series                Velocity sequence
% output:       pitch_series            Pitch sequence
%***********************************************************************************

function [position_series,yaw_series,flag,xyz,v_series,pitch_series,u]=Generate_Route_continous(uav,individual,N)
    ts=1;
    X=[uav.x uav.y uav.z uav.vel uav.theta uav.yaw];
    position_series=zeros(N,3);                      % Initial state sequence
    yaw_series=zeros(N,1);
    v_series=zeros(N,1);
    pitch_series=zeros(N,1);
    xyz=zeros(N,3);
    for i=1:N
        u(i,:)=individual(3*(i-1)+1:3*i);
        dx=System_Dynamics_Uav(X,u(i,:)');
        X = X + dx * ts;
        xy_coordinate=[X(1) X(2) X(3)];
        position_series(i,:)=Real2Grid(xy_coordinate);
        xyz(i,:)=xy_coordinate;
        v_series(i)=X(4);
        pitch_series(i)=X(5);
        yaw_series(i)=X(6);
    end
    flag=0;
end
