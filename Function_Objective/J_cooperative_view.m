function J_co_view = J_cooperative_view(uav,UAV,xy_series,tar_pred,N)
J_co_view=0;
teammate_count=[];
for i=1:size(UAV,2)
    if uav.TAR_id==UAV(i).TAR_id && uav.TAR_id~=0
        teammate_count=[teammate_count,i];
        for k=1:N
            teammate_view(i,k)=atan2(UAV(i).y-tar_pred.ypred(k),UAV(i).x-tar_pred.xpred(k));
        end
    end
end

for k=1:N
    uav_view(k)=atan2(xy_series(k,2)-tar_pred.ypred(k),xy_series(k,1)-tar_pred.xpred(k));
    for j=1:size(teammate_count,2)
        diff_view(k,teammate_count(j))=abs(uav_view(k)-teammate_view(teammate_count(j),k));
        if diff_view(k,teammate_count(j))-pi/3<0
            J_co_view=J_co_view+(diff_view(k,teammate_count(j))-pi/4)^2;  %间隔大于45°
        end
    end
end


end