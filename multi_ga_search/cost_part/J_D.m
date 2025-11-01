%**********************************************************************************************************************************
% Discription:search cost def(obs avoidance)
% Author: laotoudadianhua22
%**********************************************************************************************************************************
function JD = J_D(uav,state_series,OBS)
    JD=0;
    steps=length(state_series(1,:));
    x_series=state_series(1,:);
    y_series=state_series(2,:);
    for count=1:steps
        for count_OBS=1:length(OBS)
            d=sqrt((x_series(1,count)-OBS(count_OBS).x)^2+(y_series(1,count)-OBS(count_OBS).y)^2);
            if d>uav.safe_obs+OBS(count_OBS).r
                JD=JD+0;
            elseif d>OBS(count_OBS).r && d<uav.safe_obs+OBS(count_OBS).r
                JD=JD+2;
            elseif d<OBS(count_OBS).r
                JD=JD+1e3;
            end
        end
    end
end

