function UAV = TaskAllocation(UAV,TAR,tar_id,OBS,expected_track_num) 

tar=TAR(tar_id);

%以无人机代价函数值为依据，分配无人机任务
for i=1:size(UAV,2)
    if UAV(i).TAR_id==0
        J7 = sum(abs((UAV(i).x-tar.x).^2+(UAV(i).y-tar.y).^2-100));  %无人机周围半径10米的空域
        JC = J_C(UAV(i), [UAV(i).xg UAV(i).yg]);
        JD = ((UAV(i).z-150).^2);
        tar_pred.ypred=tar.y;
        tar_pred.xpred=tar.x;
        J_ob=J_obstacle(tar_pred,[UAV(i).x UAV(i).y UAV(i).z],OBS);

        %参数取跟踪过程均值，旋翼：3.18 1.2 1.78 0.64，固定翼：3.76 1.2 1.8 0.64
        obj_value(i) = 3.18*J7 +1.2*JD-1.78*JC+0.64*J_ob;
    else
        obj_value(i)=2e9;  %已有任务无人机，尽量不分配目标
        if UAV(i).TAR_id==tar_id  %任务重分配中，对于在跟该目标的无人机，仍继续跟踪
            expected_track_num=expected_track_num-1;
        end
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

