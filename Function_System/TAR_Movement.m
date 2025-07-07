function TAR = TAR_Movement(TAR,time,map)
[~,TAR_num]=size(TAR);

for i=1:TAR_num
    % TAR(i).vel=0;
    %% Update obstacle positions
    TAR(i).history_position(time.step,1)=TAR(i).x;
    TAR(i).history_position(time.step,2)=TAR(i).y;
    TAR(i).yaw=TAR(i).yaw+0.1*time.delta;
    TAR(i).x=TAR(i).x+1*TAR(i).vel*cos(TAR(i).yaw)*time.delta;
    TAR(i).y=TAR(i).y+1*TAR(i).vel*sin(TAR(i).yaw)*time.delta;
    
    %% Detect whether obstacles collide with the boundary
    % if TAR(i).x>=map.x_max||TAR(i).x<=map.x_min
    %     TAR(i).yaw=-(TAR(i).yaw+pi);
    %     % if TAR(i).yaw>pi
    %     %     TAR(i).yaw=TAR(i).yaw-2*pi;
    %     % elseif TAR(i).yaw<-pi
    %     %     TAR(i).yaw=TAR(i).yaw+2*pi;
    %     % end
    % end
    % if TAR(i).y>=map.y_max||TAR(i).y<=map.y_min
    %     TAR(i).yaw=-TAR(i).yaw;
    % end
end
end

