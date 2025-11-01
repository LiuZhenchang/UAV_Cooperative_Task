clear all
for i=1:100
    [ rel_xy ] = ReferenceTrajectory(i,'c',-1,-1,-1,15,1);
    rec_x(i)=rel_xy(1,1);
    rec_y(i)=rel_xy(1,2);
    z1_hat = ESO_traget_pos([4*cos(i/5);-4*sin(i/5);0],[rec_x(i);rec_y(i);0],i);
    rec_z1_1(i)=z1_hat(1);
    rec_z1_2(i)=z1_hat(2);
    plot(rec_x,rec_y);
    hold on
    plot(rec_z1_1,rec_z1_2);
end
% plot(rec_x,rec_y);
% hold on
% plot(rec_z1_1,rec_z1_2);
figure
plot(1:100,rec_y);
hold on
plot(1:100,rec_z1_2);