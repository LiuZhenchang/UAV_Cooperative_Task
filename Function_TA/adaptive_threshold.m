%*******************************************************************************************
% Function: adaptive_threshold
% Description: Calculate adaptive threshold values using a sigmoid function with parameters
%              adjusted for different types of inputs. This function maps input values to
%              threshold coefficients based on target motion characteristics.
% Input:      x - Input value for threshold calculation
% Input:      type - Type of threshold (1: target speed coefficient, 2: acceleration, 3: trajectory curvature)
% Output:     value - Threshold coefficient value between 0 and 1
%*******************************************************************************************

function value = adaptive_threshold(x,type)

if type==1  % Target motion speed term coefficient [0,20]
    k=0.3;
    theta=10;
elseif type==2  % Acceleration [0,2]
    k=4;
    theta=1;
elseif type==3  % Trajectory curvature [0,0.05] curvature
    k=170;
    theta=0.025;
else
    warning('error type');
end

value=1./(1+exp(-k*(x-theta)));

end