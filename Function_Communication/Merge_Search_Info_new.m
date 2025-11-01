%************************************************************************************************
% Discription:  Update the search information of the UAV itself based on the communication content
% input:        uav                 UAV structure
% input:        update_info         Data update time of UAVs
% output:       uav                 UAV structure
%************************************************************************************************

function uav1 = Merge_Search_Info_new(uav1,uav2)

for i=1:320  %目标存在概率地图更新
    for j=1:160
        w_uncer_1=1.01-uav1.uncer(i,j);
        w_uncer_2=1.01-uav2.uncer(i,j);
        sum_uncer=w_uncer_1+w_uncer_2;
        w_uncer_1=w_uncer_1/sum_uncer;
        w_uncer_2=w_uncer_2/sum_uncer;
        uav1.proba(i,j)=w_uncer_1*uav1.proba(i,j)+w_uncer_2*uav2.proba(i,j);
    end
end

for i=1:320  %不确定性地图更新
    for j=1:160
        uav1.uncer(i,j)=min(uav1.uncer(i,j),uav2.uncer(i,j));
    end
end

end

