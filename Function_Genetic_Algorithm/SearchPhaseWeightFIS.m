%*******************************************************************************************
% Class: SearchPhaseWeightFIS
% Description: Fuzzy inference system for adjusting UAV weights during search phase.
%              This system uses 3 input parameters (high probability area density, 
%              number of cooperative UAVs, and time pressure) to calculate 6 output
%              weight adjustments for UAV search path planning. It adaptively balances
%              between exploring high probability areas, unknown regions, collision
%              avoidance, cooperative search, field of view overlap suppression, and
%              altitude keeping based on the current search scenario.
% Input (adjust_weights): uav - Current UAV structure
% Input (adjust_weights): UAV - Array of all UAV structures
% Input (adjust_weights): i - Index of current UAV
% Input (adjust_weights): time - Time structure with step and step_max fields
% Output: adjusted_weights - Structure with 6 adjusted weight values for search planning
%*******************************************************************************************

classdef SearchPhaseWeightFIS
    properties
        fis  
    end
    
    methods
        function obj = SearchPhaseWeightFIS()
            
            obj.fis = mamfis('Name', 'SimplifiedSearchPhaseWeightFIS');
            obj = obj.setup_simplified_fis();
        end
        
        function obj = setup_simplified_fis(obj)
            % Fuzzy inference system with three inputs and six outputs
            
            %% === Define input (3 input) ===
            
            % Input 1: 
            % high-probability targets exist within unsearched areas
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'high_prob_density');
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trapmf', [0 0 0.1 0.3], 'Name', 'VL'); 
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trimf', [0.2 0.4 0.5], 'Name', 'L');   
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trimf', [0.4 0.6 0.7], 'Name', 'M');   
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trimf', [0.6 0.8 0.9], 'Name', 'H');   
            obj.fis = addMF(obj.fis, 'high_prob_density', 'trapmf', [0.8 0.9 1 1], 'Name', 'VH'); 
            
            % Input 2: no. cooperative UAV
            obj.fis = addInput(obj.fis, [0, 3], 'Name', 'cooperative_uavs');
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [0 0 0.5 1.5], 'Name', 'N'); 
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trimf', [1 1.5 2.5], 'Name', 'F');     
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [2 3 3 3], 'Name', 'M');     
            
            % Input 3: search time pressure (0-1)
            % This represents the ratio of remaining search time to total search time; a smaller value indicates greater time pressure.
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'time_pressure');
            obj.fis = addMF(obj.fis, 'time_pressure', 'trapmf', [0 0 0.1 0.3], 'Name', 'VH'); 
            obj.fis = addMF(obj.fis, 'time_pressure', 'trimf', [0.2 0.4 0.5], 'Name', 'H');   
            obj.fis = addMF(obj.fis, 'time_pressure', 'trimf', [0.4 0.6 0.7], 'Name', 'M');   
            obj.fis = addMF(obj.fis, 'time_pressure', 'trimf', [0.6 0.8 0.9], 'Name', 'L');   
            obj.fis = addMF(obj.fis, 'time_pressure', 'trapmf', [0.8 0.9 1 1], 'Name', 'VL'); 
            
            %% === Define output (6 output) ===
            
            % output1: JA1
            % High probability area coverage weight
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_JA1');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_JA1', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % output2: JA2
            % Unknown area exploration weight
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_JA2');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_JA2', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % output3: JC
            % Collision avoidance weights
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_JC');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_JC', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % output4: 
            % Cooperative Search Weight
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_J5');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_J5', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % output5: 
            % Field of view overlap suppression
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_J6');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_J6', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            % output6: 
            % Keep height
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_JD');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trapmf', [0 0 0.3 0.5], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trimf', [0.4 0.7 0.9], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trimf', [0.8 1.1 1.3], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trimf', [1.2 1.5 1.7], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_JD', 'trapmf', [1.6 1.9 2 2], 'Name', 'VH');
            
            %% === Rule base (3Input 6output) ===
            % Rule format: [Input 1, Input 2, Input 3, output1, output2, output3, output4, output5, output6, weight, Connector]
            
            rules = [
                % === Rule Group 1: High Probability Region Search ===
                % High probability density -> High JA1 weight, low JA2 weight
                4 0 0 5 2 3 3 3 3 1 1;  
                5 0 0 5 2 3 3 3 3 1 1;  
                4 1 0 5 2 3 3 3 3 1 1;  
                5 1 0 5 2 3 3 3 3 1 1;  
                
                % === Rule Group 2: Multi-machine Collaborative Search ===
% Multiple drones -> High collaboration weight, high overlap suppression weight
                0 3 0 3 3 3 4 4 3 1 1;  
                0 2 0 3 3 3 4 4 3 1 1;  
                3 3 0 3 3 3 4 4 3 1 1;  
                3 2 0 3 3 3 4 4 3 1 1;  
                
                % === Rule Group 3: Time Pressure Search ===

% High time pressure -> High JA1 weight, high JA2 weight, low security weight
                0 0 1 5 5 2 3 3 3 1 1;  
                0 0 2 5 5 2 3 3 3 1 1;  
                0 1 1 5 5 2 3 3 3 1 1;  
                0 1 2 5 5 2 3 3 3 1 1;  
                
                % === Rule Group 4: Low Probability Density Exploration ===

% Low probability density -> High JA2 weight, low JA1 weight
                1 0 0 2 5 3 3 3 3 1 1;  
                2 0 0 2 5 3 3 3 3 1 1;  
                1 1 0 2 5 3 3 3 3 1 1;  
                2 1 0 2 5 3 3 3 3 1 1;  
                
                % === Rule Group 5: Multi-Machine High-Probability Search ===

% Multiple drones + High probability density -> High JA1 weight, High collaborative weight
                4 3 0 5 3 3 4 4 3 1 1;  
                5 3 0 5 3 3 4 4 3 1 1;  
                4 2 0 5 3 3 4 4 3 1 1;  
                5 2 0 5 3 3 4 4 3 1 1;  
                
                % === Rule Group 6: High Time Pressure, High Probability ===

% High time pressure + high probability density -> Extremely high JA1 weight, low JA2 weight
                4 0 1 5 1 3 3 3 3 1 1;  
                5 0 1 5 1 3 3 3 3 1 1;  
                4 0 2 5 1 3 3 3 3 1 1;  
                5 0 2 5 1 3 3 3 3 1 1;  
                
                % === Rule Group 7: Standalone Search Strategy ===

% Uncooperative Drones -> Low Cooperative Weight, Medium Search Weight
                0 1 0 3 3 3 2 2 3 1 1;  
                3 1 0 3 3 3 2 2 3 1 1;  
                4 1 0 3 3 3 2 2 3 1 1;  
                
                % === Rule Group 8: Balanced Search Strategy ===

% Medium combination of conditions -> Balanced weights
                3 2 3 3 3 3 3 3 3 1 1;  
                3 1 3 3 3 3 3 3 3 1 1;  
                
                % === Rule Group 9: Low Time Pressure Exploration ===

% Low time pressure + low probability density -> High JA2 weight, low JA1 weight
                1 0 4 2 5 3 3 3 3 1 1;  
                2 0 4 2 5 3 3 3 3 1 1;  
                1 0 5 2 5 3 3 3 3 1 1;  
                2 0 5 2 5 3 3 3 3 1 1;  
                
                
                0 3 1 5 5 2 4 4 2 1 1;  
                0 2 1 5 5 2 4 4 2 1 1;  
                0 3 2 5 5 2 4 4 2 1 1;  
                0 2 2 5 5 2 4 4 2 1 1;  
                ];
            
            obj.fis = addRule(obj.fis, rules);
        end
        
        function adjusted_weights = adjust_weights(obj, uav, UAV, i, time)
            % Search Phase Weight Adjustment

            % Input:
            
            % high_prob_density: High-probability region density (0-1)
            
            % cooperative_uavs: Number of cooperative UAVs
            
            % time_pressure: Time pressure (0-1)
            
            % Output:
            
            % adjusted_weights: Adjusted weight structure

            high_prob_density = calculate_high_prob_density_simplified(uav);
            time_pressure = calculate_time_pressure_simplified(time);
            cooperative_uavs = count_cooperative_uavs_simplified(i, UAV);

            % Ensure the input is within range
            high_prob_density = min(max(high_prob_density, 0), 1);
            cooperative_uavs = min(max(cooperative_uavs, 0), 3);
            time_pressure = min(max(time_pressure, 0), 1);
            
            % Fuzzy reasoning
            input_vector = [high_prob_density, cooperative_uavs, time_pressure];
            output_weights = evalfis(obj.fis, input_vector);
            
            
            adjusted_weights = struct();
            adjusted_weights.w_JA1 = 8.0 * output_weights(1);  
            adjusted_weights.w_JA2 = 1.0 * output_weights(2);  
            adjusted_weights.w_JC = 4.0 * output_weights(3);   
            adjusted_weights.w_J5 = 1.0 * output_weights(4);   
            adjusted_weights.w_J6 = 1.0 * output_weights(5);   
            adjusted_weights.w_JD = 1.0 * output_weights(6);   
            
            
        end
                     
        
        
    end
end

%% Auxiliary function: Calculates a simplified version of the Input variable.
function high_prob_density = calculate_high_prob_density_simplified(uav)
    % Calculate the density of high-probability areas (0-1)

% Density of areas where high-probability targets exist, starting with high and then decreasing.

    prob_threshold = 0.2; % Default high probability threshold
    
   % Calculate the proportion of high-probability regions
    high_prob_cells = uav.proba(uav.proba>prob_threshold);
    high_prob_density = min(1.0, numel(high_prob_cells) / numel(uav.proba));
end
    
function time_pressure = calculate_time_pressure_simplified(time)
    % Calculate time pressure (0-1)

% The smaller the value, the greater the time pressure.
        
    time_ratio = time.step / time.step_max;
    % Time Pressure: The percentage of remaining time; the smaller the value, the greater the pressure.
    time_pressure = max(0, min(1.0, 1.0 - time_ratio));
end

function cooperative_uavs = count_cooperative_uavs_simplified(i, UAV)
    % Calculate the number of drones participating in the collaborative search.

    [~,uav_num]=size(UAV);
    cooperative_uavs=0;

    % The drone was within communication range and during the search phase.
    for n=1:uav_num
        if n==i
            continue;                                           % n=i repersents self
        end
        d=sqrt((UAV(i).x-UAV(n).x)^2+(UAV(i).y-UAV(n).y)^2);    % Calculate the distance between UAVs
    
        %% Information transmission begins when the distance between UAVs is less than the communication range
        if d<UAV(n).com_distance && UAV(n).TAR_id==0
            cooperative_uavs=cooperative_uavs+1;
        end
    end
end