function J_ob=J_obstacle(tar_pred,xyz,OBS)
    [pt_num,~]=size(xyz);
    [~,obs_num]=size([OBS.x]);
    J_ob=0;
    for i=1:pt_num
        for j=1:obs_num
            slope = (xyz(i,2)-tar_pred.ypred(i))/(xyz(i,1)-tar_pred.xpred(i)); % slope of ray(x-yplane) from target to UAV
            center1_to_LOS = (abs(slope*OBS(j).x - 1*OBS(j).y + tar_pred.ypred(i) - tar_pred.xpred(i)*slope)/sqrt(slope^2 + (-1)^2))-OBS(j).r; % distance between line LOS 2D and center of obstacle1
            if center1_to_LOS<=0
                slopeRef1 = (OBS(j).height/(sqrt( (tar_pred.xpred(i)-OBS(j).x)^2 + (tar_pred.ypred(i)-OBS(j).y)^2 )-OBS(j).r)) - (xyz(i,3)/(sqrt( (tar_pred.xpred(i)-xyz(i,1))^2 + (tar_pred.ypred(i)-xyz(i,2))^2 ))); % Slope of LOS between obstacle_1 Top and target in 3D
                J_ob=J_ob+max(0,slopeRef1);  
            end
        end
    end

end