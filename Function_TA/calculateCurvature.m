%*******************************************************************************************
% Function: calculateCurvature
% Description: Calculate trajectory curvature using the three-point method.
%              For interior points (excluding first and last), curvature is computed
%              using coordinates of the point and its two adjacent points.
%              Boundary points are assigned NaN values.
% Input:      points - N×2 matrix containing x and y coordinates of trajectory points
% Output:     curvature - N×1 vector of curvature values (NaN for boundary points)
%*******************************************************************************************

function curvature = calculateCurvature(points)

N = size(points, 1);
curvature = NaN(N, 1);  % Initialize curvature array

% If number of points is less than 3, cannot calculate curvature
if N < 3
    warning('Less than 3 trajectory points, unable to calculate curvature');
    return;
end

% Traverse interior points (from 2nd point to second last point)
for i = 2:(N-1)
    % Get three consecutive points
    P1 = points(i-1, :);
    P2 = points(i,   :);
    P3 = points(i+1, :);
    
    % Calculate vectors
    vec12 = P2 - P1;  % Vector from P1 to P2
    vec23 = P3 - P2;  % Vector from P2 to P3
    
    % Calculate cross product (2D cross product scalar)
    cross_product = vec12(1)*vec23(2) - vec12(2)*vec23(1);
    
    % Calculate squared lengths of each side
    d12_sq = sum(vec12.^2);
    d23_sq = sum(vec23.^2);
    d13_sq = sum((P3 - P1).^2);
    
    % Calculate denominator term
    denom = sqrt(d12_sq * d23_sq * d13_sq);
    
    % Avoid division by zero (when three points are collinear)
    if abs(denom) < eps
        curvature(i) = 0;
    else
        % Calculate signed curvature
        curvature(i) = 2 * cross_product / denom;
    end
end

% Optional: calculate absolute curvature
curvature = abs(curvature);
end