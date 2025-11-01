function [ xdesired ] = ReferenceTrajectory(t,path,i,Num_vehilce,k,N,index)
% 此函数为非线性MPC控制器生成参考信号  t  c
t=t+index*2.5*pi;
% BT_Table = struct('subtree',{'n','l','m','r','l','m','r'},...  %相对头狼的左右
%     'leftchild',{2,0,0,0,0,0,0},...  %相对其领导者的左右
%     'middlechild',{4,0,0,0,0,0,0},...
%     'rightchild',{3,0,0,0,0,0,0},...
%     'parent',{0,1,1,0,4,4,4});
% 
% normal_angle_bias = 2*pi/Num_vehilce;
% d=5;  %合围半径
% theta_guide = -1*pi/8;

% A = [0,0,0,0,0,0,0;...   #支配矩阵  2，3被1支配
%     1,0,0,0,0,0,0;...
%     1,0,0,0,0,0,0;...
%     0,0,0,0,0,0,0;...
%     4,0,0,0,0,0,0;...
%     4,0,0,0,0,0,0;...
%     1,0,0,0,0,0,0];
% D = [0,0,0,0,0,0,0;...  #拓扑矩阵
%     normal_angle_bias,0,0,0,0,0,0;...
%     -normal_angle_bias,0,0,0,0,0,0;...
%     0,0,0,0,0,0,0;...
%     -normal_angle_bias,0,0,0,0,0,0;...
%     normal_angle_bias,0,0,0,0,0,0;...
%     -2*normal_angle_bias,0,0,0,0,0,0];
% 
% if i==1||i==2||i==3
%     path='H';
% end
% if i==4||i==5||i==6
%     path='e';
% end
switch path 
        case 'e' %... eight
            x = 2*sin(t/3);
            y = -2*sin(t/3).*cos(t/3);
            z = 2*cos(t/3);
        case 'c' %... circular
            x = 20*sin(t/5);
            y = 20*cos(t/5);
            z = 0*ones(1,length(t));
        case 'h' %... Helix
            x = 8*sin(0.3*t);
            y = 8*cos(0.3*t);
            z = 0.15*t;
        case 'H' %... Complex Helix
            x = 3*(sin(0.2*t)-(sin(0.2*t)).^3);
            y = 3*(cos(0.2*t)-(cos(0.2*t)).^3);
            z = 0.1*t;
        case 'p' %... P2P
            x = 18*ones(1,length(t));
            y = 0*ones(1,length(t));
            z = 5*ones(1,length(t));
end

% if i==0
%     ref_relative_position=[0;0;0];
% elseif i==1||i==4
    % ref_relative_position=[d*cos(theta_guide);d*sin(theta_guide);0];
    % x=x+ref_relative_position(1,:);
    % y=y+ref_relative_position(2,:);
% else
%     [~,theta1] = Calc_Dis_Bearing(x0_predict(1:2,BT_Table(i).parent,k), [x;y]);
%     for h=1:Num_vehilce
%         if A(i,h)~=0
%             ref_relative_position=[d*(cos(theta1 + D(i,h))-cos(theta1));d*(sin(theta1 + D(i,h))-sin(theta1));0];
%         end
%     end
%     x=x0_predict(1,BT_Table(i).parent,k)+ref_relative_position(1,:);
%     y=x0_predict(2,BT_Table(i).parent,k)+ref_relative_position(2,:);
% end

phi = zeros(1,length(t));
theta = zeros(1,length(t));
psi = zeros(1,length(t));
xdot = zeros(1,length(t));
ydot = zeros(1,length(t));
zdot = zeros(1,length(t));
phidot = zeros(1,length(t));
thetadot = zeros(1,length(t));
psidot = zeros(1,length(t));

xdesired = [x y z phi theta psi xdot ydot zdot phidot thetadot psidot];
for i=1:N-1
    t=t+1;
    x = 20*sin(t/5);
    y = 20*cos(t/5);
    xdesired=[xdesired;[x y z phi theta psi xdot ydot zdot phidot thetadot psidot]];
end
%1:leader1,2,3,4:leader2,5,6,

