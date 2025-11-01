function value = adaptive_threshold(x,type)
%ADAPTIVE_THRESHOLD 此处显示有关此函数的摘要
%   此处显示详细说明

if type==1  %目标运动速度项系数  [0,10]
    k=0.8;
    theta=5;
elseif type==2  %加速度   [0,2]
    k=4;
    theta=1;
elseif type==3  %轨迹曲率  [0,0.05]  曲率
    k=170;
    theta=0.025;
else
    warning('error type');
end

value=1./(1+exp(-k*(x-theta)));

end

