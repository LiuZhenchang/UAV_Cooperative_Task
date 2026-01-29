%*******************************************************************************************
% Function: Update_Probability
% Description: Update the target existence probability in a grid using Bayesian updating rules.
%              When a target is detected (b=1), applies Bayesian update with detection probability.
%              When no target is detected (b=0), applies Bayesian update for missed detection
%              and considers probability diffusion from neighboring grids.
% Input:      p - Current probability matrix (map)
% Input:      x - X-coordinate (grid index) of current grid
% Input:      y - Y-coordinate (grid index) of current grid
% Input:      pd - Detection probability (probability sensor detects target when target exists)
% Input:      pf - False alarm probability (probability sensor reports target when no target exists)
% Input:      b - Detection result (1: target detected, 0: no target detected)
% Output:     p_update - Updated probability value
%*******************************************************************************************

function p_update = Update_Probability(p,x,y,pd,pf,b)
p_update=0;
lamda_d=0.01;  % Diffusion rate
if b==1
    p_update=pd*p(x,y)/((pd*p(x,y))+(pf*(1-p(x,y))));          % Detected target
end
if b==0
    p_update_1=(1-pd)*p(x,y)/((1-pd)*p(x,y)+(1-pf)*(1-p(x,y)));  % Not detected target - decreases in iterative updates when not 1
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