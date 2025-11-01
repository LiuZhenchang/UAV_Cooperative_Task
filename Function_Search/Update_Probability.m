%***********************************************************************
% Discription:  Update target existance probability
% input:        p                   Target existance probability
% input:        pd                  Target detection probability
% input:        pf                  Target false alarm probability
% input:        b                   Target flag
% output:       p_update            Updated target existance probability
%************************************************************************

function p_update = Update_Probability(p,x,y,pd,pf,b)
p_update=0;
lamda_d=0.01;  %扩散率
if b==1
    p_update=pd*p(x,y)/((pd*p(x,y))+(pf*(1-p(x,y))));          % Detedted target
end
if b==0
    p_update_1=(1-pd)*p(x,y)/((1-pd)*p(x,y)+(1-pf)*(1-p(x,y)));  % Not detedted target 当不为1时，会在迭代更新中递减
    p_update_2=-8*p_update_1;
    for i_x_proba=-1:1
        for i_y_proba=-1:1
            if i_x_proba==0 && i_y_proba==0
                continue
            end
            if x+i_x_proba<1 || x+i_x_proba>320
                continue
            end
            if y+i_y_proba<1 || y+i_y_proba>160
                continue
            end
            p_update_2=p_update_2+p(x+i_x_proba,y+i_y_proba);
        end
    end
    p_update=min(1,p_update_1+lamda_d*p_update_2);
end
end