function UAV = TaskAllocation(UAV,TAR,tar_id,OBS) 
% ta=matchpairs(distance_matrix,cost,target);  %用matlab内置函数求解线性任务分配

%% 先判断需要的架数，再分配无人机
tar=TAR(tar_id);

N = size(tar.history_position, 1);
if N < 3
    warning('轨迹点少于3个，无法计算曲率');
    return;
end

%先计算机动性，根据机动性确定需要的架数
[~, acceleration_magnitude,~,vel_magnitude] = cal_Acceleration(tar.history_position(end-2:end,:));
curvature = calculateCurvature(tar.history_position(end-2:end,:));
value1 = adaptive_threshold(vel_magnitude,1);
value2 = adaptive_threshold(acceleration_magnitude,2);
value3 = adaptive_threshold(curvature,3);  

weight1=1/3;
weight2=1/3;
weight3=1/3;

flexibility_tar=weight1*value1+weight2*value2+weight3*value3;  %目标机动性量化
flexibility_tar=flexibility_tar(2);

if flexibility_tar<0.3
    expected_track_num=1;
elseif flexibility_tar<0.6
    expected_track_num=2;
else
    expected_track_num=3;
end

%以无人机代价函数值为依据，分配无人机任务
for i=1:size(UAV,2)
    if UAV(i).TAR_id==0
        J7 = sum(abs((UAV(i).x-tar.x).^2+(UAV(i).y-tar.y).^2-100));  %无人机周围半径10米的空域
        JC = J_C(UAV(i), [UAV(i).xg UAV(i).yg]);
        JD=-8e-1*((UAV(i).z-150).^2);
        tar_pred.ypred=tar.y;
        tar_pred.xpred=tar.x;
        J_ob=J_obstacle(tar_pred,[UAV(i).x UAV(i).y UAV(i).z],OBS);
        obj_value(i) = 3*J7 -JD-0.1*JC+J_ob;
    else
        obj_value(i)=2e9;  %已有任务无人机，尽量不分配目标
    end
end

% 设计分配方法
while expected_track_num>0
    for i=1:expected_track_num
        distance_matrix(i,:)=obj_value;
    end
    
    tar_result=matchpairs(distance_matrix,1e9,'min');  %用matlab内置匈牙利算法函数求解线性任务分配
    
    if expected_track_num==size(tar_result,1)
        for i=1:expected_track_num
            UAV(tar_result(i,2)).TAR_id=tar_id;
            % UAV(tar_result(i,2)).TAR_vel_estimated=vel_magnitude;
        end
        
        for i=1:size(UAV,2)
            UAV(i).target_info(tar_id,4)=1;
        end
        break
    end
    
    expected_track_num=expected_track_num-1;
end

if expected_track_num==0
    warning('分配失败');
    for i=1:size(UAV,2)
        UAV(i).target_info(tar_id,1)=0;
    end
end

end

