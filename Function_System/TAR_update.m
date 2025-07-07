function tar_pred = TAR_update(tar,map,N,time)
tar_pred=tar;
tar_pred.x_pred = [];
tar_pred.y_pred = [];
for i=1:N
    tar_pred=TAR_Movement(tar_pred,time,map);
    tar_pred.x_pred=[tar_pred.x_pred;tar_pred.x];
    tar_pred.y_pred=[tar_pred.y_pred;tar_pred.y];
end

