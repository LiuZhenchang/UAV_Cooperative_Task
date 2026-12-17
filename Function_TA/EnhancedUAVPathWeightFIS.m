%*******************************************************************************************
% Class: EnhancedUAVPathWeightFIS
% Description: Enhanced Multi-Input Multi-Output (MIMO) fuzzy inference system for UAV path 
%              weight adjustment. This system uses 7 input parameters (target proximity, speed,
%              cooperative UAVs, occlusion level, collision risk, altitude error, and circular
%              requirement) to calculate 8 output weight adjustments for UAV path planning.
%              It adaptively adjusts weights for tracking, altitude keeping, collision avoidance,
%              vision, energy efficiency, cooperative viewing, velocity consistency, and circular
%              tracking based on complex operational scenarios.
% Input (adjust_weights): UAV - UAV structure array
% Input (adjust_weights): index - Index of current UAV in array
% Input (adjust_weights): tar - Target structure
% Input (adjust_weights): OBS - Obstacle structure array
% Input (adjust_weights): property - Property structure containing UAV parameters
% Output: adjusted_weights - Structure with 8 adjusted weight values for path planning
%*******************************************************************************************

classdef EnhancedUAVPathWeightFIS
    properties
        fis  % Multi-input multi-output fuzzy inference system
    end
    
    methods
        function obj = EnhancedUAVPathWeightFIS()
            % Constructor - create enhanced MIMO fuzzy inference system
            obj.fis = mamfis('Name', 'EnhancedUAVPathWeightMIMO_FIS');
            obj = obj.setup_enhanced_mimo_fis();
        end
        
        function obj = setup_enhanced_mimo_fis(obj)
            % Set up enhanced MIMO fuzzy inference system (7 inputs 8 outputs)
            
            %% === Input variable definitions ===
            
            % Input 1: Target proximity (0-200 meters)
            obj.fis = addInput(obj.fis, [0, 200], 'Name', 'target_proximity');
            obj.fis = addMF(obj.fis, 'target_proximity', 'trapmf', [0 0 10 25], 'Name', 'VL');  % Very close
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [15 35 55], 'Name', 'L');     % Close
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [40 65 90], 'Name', 'M');     % Medium
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [75 100 125], 'Name', 'H');   % Far
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [110 135 160], 'Name', 'VH');  % Very far
            obj.fis = addMF(obj.fis, 'target_proximity', 'trapmf', [150 175 200 200], 'Name', 'EH'); % Extremely far
            
            % Input 2: Target speed (0-20 meters/second)
            obj.fis = addInput(obj.fis, [0, 20], 'Name', 'target_speed');
            obj.fis = addMF(obj.fis, 'target_speed', 'trapmf', [0 0 2 4], 'Name', 'VL');       % Extremely slow
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [3 6 9], 'Name', 'L');      % Very slow
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [8 11 14], 'Name', 'M');         % Slow
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [13 15 17], 'Name', 'H');     % Medium
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [16 18 19], 'Name', 'VH');         % Fast
            obj.fis = addMF(obj.fis, 'target_speed', 'trapmf', [18 19 20 20], 'Name', 'EH');    % Extremely fast
            
            % Input 3: Number of cooperative UAVs (0-3)
            obj.fis = addInput(obj.fis, [0, 3], 'Name', 'cooperative_uavs');
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [0 0 0.3 0.8], 'Name', 'N');  % None
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trimf', [0.5 1 1.5], 'Name', 'F');     % Few
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trimf', [1.2 1.8 2.3], 'Name', 'M');  % Medium
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [2 2.5 3 3], 'Name', 'H');   % Many
            
            % Input 4: Obstacle occlusion level (0-1)
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'occlusion_level');
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trapmf', [0 0 0.05 0.15], 'Name', 'NC'); % No occlusion
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trimf', [0.1 0.25 0.4], 'Name', 'VL');   % Very low
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trimf', [0.3 0.45 0.6], 'Name', 'L');    % Low
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trimf', [0.5 0.65 0.8], 'Name', 'M');    % Medium
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trimf', [0.7 0.85 0.95], 'Name', 'H');    % High
            obj.fis = addMF(obj.fis, 'occlusion_level', 'trapmf', [0.9 0.95 1 1], 'Name', 'VH');  % Very high
            
            % Input 5: Collision avoidance risk (0-1)
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'collision_risk');
            obj.fis = addMF(obj.fis, 'collision_risk', 'trapmf', [0 0 0.05 0.15], 'Name', 'VL');  % Very safe
            obj.fis = addMF(obj.fis, 'collision_risk', 'trimf', [0.1 0.25 0.4], 'Name', 'L');     % Safe
            obj.fis = addMF(obj.fis, 'collision_risk', 'trimf', [0.3 0.45 0.6], 'Name', 'M');     % Low risk
            obj.fis = addMF(obj.fis, 'collision_risk', 'trimf', [0.5 0.65 0.8], 'Name', 'H');     % Medium risk
            obj.fis = addMF(obj.fis, 'collision_risk', 'trimf', [0.7 0.85 0.95], 'Name', 'VH');     % High risk
            obj.fis = addMF(obj.fis, 'collision_risk', 'trapmf', [0.9 0.95 1 1], 'Name', 'EH');   % Extremely high risk
            
            % Input 6: Altitude error (0-100 meters)
            obj.fis = addInput(obj.fis, [0, 100], 'Name', 'altitude_error');
            obj.fis = addMF(obj.fis, 'altitude_error', 'trapmf', [0 0 2 8], 'Name', 'VL');       % Very small
            obj.fis = addMF(obj.fis, 'altitude_error', 'trimf', [5 15 25], 'Name', 'L');         % Small
            obj.fis = addMF(obj.fis, 'altitude_error', 'trimf', [20 35 50], 'Name', 'M');        % Medium
            obj.fis = addMF(obj.fis, 'altitude_error', 'trimf', [45 60 75], 'Name', 'H');        % Large
            obj.fis = addMF(obj.fis, 'altitude_error', 'trimf', [70 85 95], 'Name', 'VH');        % Very large
            obj.fis = addMF(obj.fis, 'altitude_error', 'trapmf', [90 95 100 100], 'Name', 'EH');  % Extremely large
            
            % Input 7: Circular requirement (0-1)
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'circular_requirement');
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trapmf', [0 0 0.1 0.25], 'Name', 'VL'); % Very low
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trimf', [0.2 0.35 0.5], 'Name', 'L');    % Low
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trimf', [0.4 0.55 0.7], 'Name', 'M');   % Medium
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trimf', [0.65 0.8 0.9], 'Name', 'H');    % High
            obj.fis = addMF(obj.fis, 'circular_requirement', 'trapmf', [0.85 0.92 1 1], 'Name', 'VH'); % Very high
            
            %% === Output variable definitions (8 outputs) ===
            
            % Output 1: Target tracking weight adjustment (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_track');
            obj.fis = addMF(obj.fis, 'delta_track', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_track', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_track', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_track', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_track', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_track', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % Output 2: Altitude keeping weight adjustment (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_altitude');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_altitude', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % Output 3: Collision avoidance weight adjustment (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_collision');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_collision', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % Output 4: Vision obstacle weight adjustment (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_vision');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_vision', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % Output 5: Energy efficiency weight adjustment (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_energy');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_energy', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % Output 6: Cooperative viewing angle weight adjustment (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_co_view');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_co_view', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % Output 7: Velocity consistency weight adjustment (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_velocity');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_velocity', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            % Output 8: Circular tracking weight adjustment (0-2)
            obj.fis = addOutput(obj.fis, [0, 2], 'Name', 'delta_circular');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trapmf', [0 0 0.2 0.4], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trimf', [0.3 0.5 0.7], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trimf', [0.6 0.8 1.0], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trimf', [0.9 1.2 1.5], 'Name', 'H');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trimf', [1.4 1.7 1.9], 'Name', 'VH');
            obj.fis = addMF(obj.fis, 'delta_circular', 'trapmf', [1.8 1.95 2 2], 'Name', 'EH');
            
            %% === Extended fuzzy rule base (7 inputs 8 outputs) ===
            % Rule format: [input1, input2, input3, input4, input5, input6, input7, output1, output2, output3, output4, output5, output6, output7, output8, weight, connector]
            
            rules = [
                % === Rule group 1: Precise tracking scenario (close distance slow target) ===
                % Close distance + extremely slow/very slow speed + low circular requirement -> extremely high tracking weight, high circular weight
                1 1 0 0 0 0 0 6 3 2 2 3 2 3 5 1 1;  % VS distance, ES speed -> EH, M, S, S, M, S, M, H
                1 2 0 0 0 0 0 6 3 2 2 3 2 3 5 1 1;  % VS distance, VS speed -> EH, M, S, S, M, S, M, H
                2 1 0 0 0 0 0 5 3 2 2 3 2 3 5 1 1;  % S distance, ES speed -> VH, M, S, S, M, S, M, H
                2 2 0 0 0 0 0 5 3 2 2 3 2 3 5 1 1;  % S distance, VS speed -> VH, M, S, S, M, S, M, H
                1 1 0 0 0 0 4 6 3 2 2 3 2 3 6 1 1;  % VS distance, ES speed, H circular requirement -> EH, M, S, S, M, S, M, EH
                1 2 0 0 0 0 4 6 3 2 2 3 2 3 6 1 1;  % VS distance, VS speed, H circular requirement -> EH, M, S, S, M, S, M, EH
                
                % === Rule group 2: High speed tracking scenario (close distance fast target) ===
                % Close distance + fast/extremely fast speed -> high tracking weight, high velocity consistency, low circular weight
                1 5 0 0 0 0 0 5 3 2 2 2 2 5 2 1 1;  % VS distance, F speed -> VH, M, S, S, S, S, VH, S
                1 6 0 0 0 0 0 5 3 2 2 2 2 6 2 1 1;  % VS distance, EF speed -> VH, M, S, S, S, S, EH, S
                2 5 0 0 0 0 0 4 3 2 2 2 2 5 2 1 1;  % S distance, F speed -> H, M, S, S, S, S, VH, S
                2 6 0 0 0 0 0 4 3 2 2 2 2 6 2 1 1;  % S distance, EF speed -> H, M, S, S, S, S, EH, S
                1 5 0 0 0 0 1 5 3 2 2 2 2 5 1 1 1;  % VS distance, F speed, VL circular requirement -> VH, M, S, S, S, S, VH, VL
                1 6 0 0 0 0 1 5 3 2 2 2 2 6 1 1 1;  % VS distance, EF speed, VL circular requirement -> VH, M, S, S, S, S, EH, VL
                
                % === Rule group 3: Medium distance tracking scenario ===
                % Medium distance + medium speed -> balanced weight strategy
                3 4 0 0 0 0 0 4 3 3 3 3 3 4 4 1 1;  % M distance, M speed -> H, M, M, M, M, M, H, H
                3 3 0 0 0 0 0 4 3 3 3 3 3 3 4 1 1;  % M distance, S speed -> H, M, M, M, M, M, M, H
                3 5 0 0 0 0 0 4 3 3 3 3 3 5 3 1 1;  % M distance, F speed -> H, M, M, M, M, M, VH, M
                4 4 0 0 0 0 0 3 3 3 3 3 3 4 4 1 1;  % L distance, M speed -> M, M, M, M, M, M, H, H
                4 3 0 0 0 0 0 3 3 3 3 3 3 3 4 1 1;  % L distance, S speed -> M, M, M, M, M, M, M, H
                
                % === Rule group 4: Long distance tracking scenario ===
                % Long distance + slow speed -> high circular weight, high energy efficiency, medium tracking weight
                5 1 0 0 0 0 0 3 3 2 2 4 2 2 5 1 1;  % VL distance, ES speed -> M, M, S, S, H, S, S, VH
                5 2 0 0 0 0 0 3 3 2 2 4 2 2 5 1 1;  % VL distance, VS speed -> M, M, S, S, H, S, S, VH
                6 1 0 0 0 0 0 2 3 2 2 4 2 2 5 1 1;  % EL distance, ES speed -> S, M, S, S, H, S, S, VH
                6 2 0 0 0 0 0 2 3 2 2 4 2 2 5 1 1;  % EL distance, VS speed -> S, M, S, S, H, S, S, VH
                5 1 0 0 0 0 4 3 3 2 2 4 2 2 6 1 1;  % VL distance, ES speed, H circular requirement -> M, M, S, S, H, S, S, EH
                5 2 0 0 0 0 4 3 3 2 2 4 2 2 6 1 1;  % VL distance, VS speed, H circular requirement -> M, M, S, S, H, S, S, EH
                
                % === Rule group 5: High occlusion scenario ===
                % High occlusion + any distance -> high vision weight, high collision avoidance weight
                0 0 0 5 0 0 0 2 3 4 5 3 3 3 3 1 1;  % H occlusion -> S, M, H, VH, M, M, M, M
                0 0 0 6 0 0 0 2 3 5 6 3 3 3 3 1 1;  % VH occlusion -> S, M, VH, EH, M, M, M, M
                1 0 0 5 0 0 0 3 3 4 5 3 3 3 3 1 1;  % VS distance, H occlusion -> M, M, H, VH, M, M, M, M
                2 0 0 5 0 0 0 3 3 4 5 3 3 3 3 1 1;  % S distance, H occlusion -> M, M, H, VH, M, M, M, M
                3 0 0 5 0 0 0 3 3 4 5 3 3 3 3 1 1;  % M distance, H occlusion -> M, M, H, VH, M, M, M, M
                4 0 0 5 0 0 0 3 3 4 5 3 3 3 3 1 1;  % L distance, H occlusion -> M, M, H, VH, M, M, M, M
                
                % === Rule group 6: High risk scenario ===
                % High risk + any condition -> high collision avoidance weight, conservative tracking strategy
                0 0 0 0 5 0 0 2 3 5 3 3 3 3 2 1 1;  % H risk -> S, M, VH, M, M, M, M, S
                0 0 0 0 6 0 0 2 3 6 3 3 3 3 2 1 1;  % VH risk -> S, M, EH, M, M, M, M, S
                1 0 0 0 5 0 0 3 3 5 3 3 3 3 2 1 1;  % VS distance, H risk -> M, M, VH, M, M, M, M, S
                2 0 0 0 5 0 0 3 3 5 3 3 3 3 2 1 1;  % S distance, H risk -> M, M, VH, M, M, M, M, S
                3 0 0 0 5 0 0 3 3 5 3 3 3 3 2 1 1;  % M distance, H risk -> M, M, VH, M, M, M, M, S
                4 0 0 0 5 0 0 3 3 5 3 3 3 3 2 1 1;  % L distance, H risk -> M, M, VH, M, M, M, M, S
                
                % === Rule group 7: High occlusion and high risk combined scenario ===
                % High occlusion + high risk -> extremely high safety weight, extremely low tracking weight
                0 0 0 5 5 0 0 1 3 6 6 3 3 3 1 1 1;  % H occlusion, H risk -> VL, M, EH, EH, M, M, M, VL
                0 0 0 6 5 0 0 1 3 6 6 3 3 3 1 1 1;  % VH occlusion, H risk -> VL, M, EH, EH, M, M, M, VL
                0 0 0 5 6 0 0 1 3 6 6 3 3 3 1 1 1;  % H occlusion, VH risk -> VL, M, EH, EH, M, M, M, VL
                0 0 0 6 6 0 0 1 3 6 6 3 3 3 1 1 1;  % VH occlusion, VH risk -> VL, M, EH, EH, M, M, M, VL
                1 0 0 5 5 0 0 2 3 6 6 3 3 3 1 1 1;  % VS distance, H occlusion, H risk -> S, M, EH, EH, M, M, M, VL
                2 0 0 5 5 0 0 2 3 6 6 3 3 3 1 1 1;  % S distance, H occlusion, H risk -> S, M, EH, EH, M, M, M, VL
                
                % === Rule group 8: Multi-UAV cooperative scenario ===
                % Many UAVs + medium distance -> high cooperative weight, high collision avoidance weight
                0 0 3 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % M cooperative -> M, M, H, M, M, VH, M, M
                0 0 4 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % H cooperative -> M, M, H, M, M, VH, M, M
                3 0 3 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % M distance, M cooperative -> M, M, H, M, M, VH, M, M
                4 0 3 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % L distance, M cooperative -> M, M, H, M, M, VH, M, M
                3 0 4 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % M distance, H cooperative -> M, M, H, M, M, VH, M, M
                4 0 4 0 0 0 0 3 3 4 3 3 5 3 3 1 1;  % L distance, H cooperative -> M, M, H, M, M, VH, M, M
                
                % === Rule group 9: Large altitude error scenario ===
                % Large altitude error -> high altitude keeping weight, reduce other non-critical weights
                0 0 0 0 0 5 0 2 5 2 2 2 2 2 2 1 1;  % L error -> S, VH, S, S, S, S, S, S
                0 0 0 0 0 6 0 2 6 2 2 2 2 2 2 1 1;  % VL error -> S, EH, S, S, S, S, S, S
                1 0 0 0 0 5 0 3 5 2 2 2 2 2 2 1 1;  % VS distance, L error -> M, VH, S, S, S, S, S, S
                2 0 0 0 0 5 0 3 5 2 2 2 2 2 2 1 1;  % S distance, L error -> M, VH, S, S, S, S, S, S
                3 0 0 0 0 5 0 3 5 2 2 2 2 2 2 1 1;  % M distance, L error -> M, VH, S, S, S, S, S, S
                4 0 0 0 0 5 0 3 5 2 2 2 2 2 2 1 1;  % L distance, L error -> M, VH, S, S, S, S, S, S
                
                % === Rule group 10: High circular requirement scenario ===
                % High circular requirement + slow speed -> extremely high circular weight, high tracking weight
                0 1 0 0 0 0 4 4 3 2 2 3 2 2 6 1 1;  % ES speed, H circular requirement -> H, M, S, S, M, S, S, EH
                0 2 0 0 0 0 4 4 3 2 2 3 2 2 6 1 1;  % VS speed, H circular requirement -> H, M, S, S, M, S, S, EH
                0 1 0 0 0 0 5 4 3 2 2 3 2 2 6 1 1;  % ES speed, VH circular requirement -> H, M, S, S, M, S, S, EH
                0 2 0 0 0 0 5 4 3 2 2 3 2 2 6 1 1;  % VS speed, VH circular requirement -> H, M, S, S, M, S, S, EH
                1 1 0 0 0 0 4 5 3 2 2 3 2 2 6 1 1;  % VS distance, ES speed, H circular requirement -> VH, M, S, S, M, S, S, EH
                1 2 0 0 0 0 4 5 3 2 2 3 2 2 6 1 1;  % VS distance, VS speed, H circular requirement -> VH, M, S, S, M, S, S, EH
                
                % === Rule group 11: Low circular requirement scenario ===
                % Low circular requirement + fast speed -> low circular weight, high velocity consistency weight
                0 5 0 0 0 0 1 4 3 2 2 2 2 5 1 1 1;  % F speed, VL circular requirement -> H, M, S, S, S, S, VH, VL
                0 6 0 0 0 0 1 4 3 2 2 2 2 6 1 1 1;  % EF speed, VL circular requirement -> H, M, S, S, S, S, EH, VL
                0 5 0 0 0 0 2 4 3 2 2 2 2 5 2 1 1;  % F speed, L circular requirement -> H, M, S, S, S, S, VH, S
                0 6 0 0 0 0 2 4 3 2 2 2 2 6 2 1 1;  % EF speed, L circular requirement -> H, M, S, S, S, S, EH, S
                1 5 0 0 0 0 1 5 3 2 2 2 2 5 1 1 1;  % VS distance, F speed, VL circular requirement -> VH, M, S, S, S, S, VH, VL
                1 6 0 0 0 0 1 5 3 2 2 2 2 6 1 1 1;  % VS distance, EF speed, VL circular requirement -> VH, M, S, S, S, S, EH, VL
                
                % === Rule group 12: Energy optimization scenario ===
                % Long distance + medium speed + low risk -> high energy efficiency weight
                5 4 0 0 1 0 0 2 3 2 2 5 2 3 3 1 1;  % VL distance, M speed, S risk -> S, M, S, S, VH, S, M, M
                6 4 0 0 1 0 0 2 3 2 2 5 2 3 3 1 1;  % EL distance, M speed, S risk -> S, M, S, S, VH, S, M, M
                5 3 0 0 1 0 0 2 3 2 2 5 2 3 3 1 1;  % VL distance, S speed, S risk -> S, M, S, S, VH, S, M, M
                6 3 0 0 1 0 0 2 3 2 2 5 2 3 3 1 1;  % EL distance, S speed, S risk -> S, M, S, S, VH, S, M, M
                5 4 0 0 2 0 0 2 3 2 2 5 2 3 3 1 1;  % VL distance, M speed, L risk -> S, M, S, S, VH, S, M, M
                6 4 0 0 2 0 0 2 3 2 2 5 2 3 3 1 1;  % EL distance, M speed, L risk -> S, M, S, S, VH, S, M, M
                
                % === Rule group 13: Emergency obstacle avoidance scenario ===
                % Close distance + fast speed + high occlusion + high risk -> extremely high safety weight
                1 5 0 5 5 0 0 2 3 6 6 2 2 4 1 1 1;  % VS distance, F speed, H occlusion, H risk -> S, M, EH, EH, S, S, H, VL
                1 6 0 5 5 0 0 2 3 6 6 2 2 4 1 1 1;  % VS distance, EF speed, H occlusion, H risk -> S, M, EH, EH, S, S, H, VL
                2 5 0 5 5 0 0 2 3 6 6 2 2 4 1 1 1;  % S distance, F speed, H occlusion, H risk -> S, M, EH, EH, S, S, H, VL
                2 6 0 5 5 0 0 2 3 6 6 2 2 4 1 1 1;  % S distance, EF speed, H occlusion, H risk -> S, M, EH, EH, S, S, H, VL
                1 5 0 6 5 0 0 2 3 6 6 2 2 4 1 1 1;  % VS distance, F speed, VH occlusion, H risk -> S, M, EH, EH, S, S, H, VL
                1 6 0 6 5 0 0 2 3 6 6 2 2 4 1 1 1;  % VS distance, EF speed, VH occlusion, H risk -> S, M, EH, EH, S, S, H, VL
                
                % === Rule group 14: Precise circular tracking scenario ===
                % Close distance + extremely slow speed + high circular requirement -> extremely high circular weight, extremely high tracking weight
                1 1 0 0 0 0 5 6 3 2 2 3 2 2 6 1 1;  % VS distance, ES speed, VH circular requirement -> EH, M, S, S, M, S, S, EH
                2 1 0 0 0 0 5 5 3 2 2 3 2 2 6 1 1;  % S distance, ES speed, VH circular requirement -> VH, M, S, S, M, S, S, EH
                1 2 0 0 0 0 5 6 3 2 2 3 2 2 6 1 1;  % VS distance, VS speed, VH circular requirement -> EH, M, S, S, M, S, S, EH
                2 2 0 0 0 0 5 5 3 2 2 3 2 2 6 1 1;  % S distance, VS speed, VH circular requirement -> VH, M, S, S, M, S, S, EH
                
                % === Rule group 15: Complex environment comprehensive tracking ===
                % Medium condition combination + medium circular requirement -> balanced weight strategy
                3 4 2 3 3 3 3 4 4 4 4 4 4 4 4 1 1;  % All medium -> H, H, H, H, H, H, H, H
                4 3 2 3 3 3 3 3 3 3 3 3 3 3 3 1 1;  % All medium low -> M, M, M, M, M, M, M, M
                2 5 1 2 2 2 2 4 3 3 3 3 3 5 3 1 1;  % Upper combination -> H, M, M, M, M, M, VH, M
                
                % === Rule group 16: Extreme condition safety mode ===
                % Extreme danger conditions -> extremely high safety weight, extremely low tracking and circular weights
                0 0 0 6 6 6 0 1 4 6 6 2 2 2 1 1 1;  % VH occlusion, VH risk, EL error -> VL, H, EH, EH, S, S, S, VL
                1 0 0 6 6 6 0 1 4 6 6 2 2 2 1 1 1;  % VS distance, VH occlusion, VH risk, EL error -> VL, H, EH, EH, S, S, S, VL
                2 0 0 6 6 6 0 1 4 6 6 2 2 2 1 1 1;  % S distance, VH occlusion, VH risk, EL error -> VL, H, EH, EH, S, S, S, VL
                
                % === Rule group 17: Performance optimization scenario ===
                % Good conditions + low circular requirement -> performance optimization weights
                1 4 0 1 1 1 1 5 3 2 2 4 2 5 2 1 1;  % VS distance, M speed, NC occlusion, VS risk, VS error, VL circular requirement -> VH, M, S, S, H, S, VH, S
                2 4 0 1 1 1 1 4 3 2 2 4 2 5 2 1 1;  % S distance, M speed, NC occlusion, VS risk, VS error, VL circular requirement -> H, M, S, S, H, S, VH, S
                3 4 0 1 1 1 1 4 3 2 2 4 2 5 2 1 1;  % M distance, M speed, NC occlusion, VS risk, VS error, VL circular requirement -> H, M, S, S, H, S, VH, S
                
                % === Rule group 18: Adaptive tracking strategy ===
                % Adaptive adjustment of tracking strategy based on circular requirement
                0 0 0 0 0 0 4 4 3 2 2 3 2 2 5 1 1;  % H circular requirement -> H, M, S, S, M, S, S, VH
                0 0 0 0 0 0 5 4 3 2 2 3 2 2 6 1 1;  % VH circular requirement -> H, M, S, S, M, S, S, EH
                0 0 0 0 0 0 1 4 3 2 2 3 2 4 2 1 1;  % VL circular requirement -> H, M, S, S, M, S, H, S
                0 0 0 0 0 0 2 4 3 2 2 3 2 4 2 1 1;  % L circular requirement -> H, M, S, S, M, S, H, S
                
                % === Rule group 19: Speed adaptive tracking ===
                % Adaptive adjustment of strategy based on target speed
                0 1 0 0 0 0 0 4 3 2 2 3 2 2 5 1 1;  % ES speed -> H, M, S, S, M, S, S, VH
                0 2 0 0 0 0 0 4 3 2 2 3 2 2 5 1 1;  % VS speed -> H, M, S, S, M, S, S, VH
                0 3 0 0 0 0 0 4 3 2 2 3 2 3 4 1 1;  % S speed -> H, M, S, S, M, S, M, H
                0 4 0 0 0 0 0 4 3 2 2 3 2 4 3 1 1;  % M speed -> H, M, S, S, M, S, H, M
                0 5 0 0 0 0 0 4 3 2 2 3 2 5 2 1 1;  % F speed -> H, M, S, S, M, S, VH, S
                0 6 0 0 0 0 0 4 3 2 2 3 2 6 2 1 1;  % EF speed -> H, M, S, S, M, S, EH, S
                
                % === Rule group 20: Distance adaptive tracking ===
                % Adaptive adjustment of strategy based on target distance
                1 0 0 0 0 0 0 5 3 2 2 3 2 3 5 1 1;  % VS distance -> VH, M, S, S, M, S, M, VH
                2 0 0 0 0 0 0 4 3 2 2 3 2 3 4 1 1;  % S distance -> H, M, S, S, M, S, M, H
                3 0 0 0 0 0 0 4 3 2 2 3 2 3 4 1 1;  % M distance -> H, M, S, S, M, S, M, H
                4 0 0 0 0 0 0 3 3 2 2 3 2 3 4 1 1;  % L distance -> M, M, S, S, M, S, M, H
                5 0 0 0 0 0 0 3 3 2 2 4 2 3 4 1 1;  % VL distance -> M, M, S, S, H, S, M, H
                6 0 0 0 0 0 0 2 3 2 2 4 2 3 4 1 1;  % EL distance -> S, M, S, S, H, S, M, H
                ];
            
            obj.fis = addRule(obj.fis, rules);
        end
        
        function adjusted_weights = adjust_weights(obj, UAV, index, tar, OBS, property)
            % Enhanced weight adjustment - 7 inputs 8 outputs
            % Input:
            %   target_dist: Target distance (meters)
            %   target_speed: Target speed (meters/second)
            %   coop_uavs: Number of cooperative UAVs
            %   occlusion_level: Obstacle occlusion level (0-1)
            %   collision_risk: Collision avoidance risk (0-1)
            %   altitude_error: Altitude error (meters)
            %   circular_requirement: Circular requirement (0-1)
            % Output:
            %   adjusted_weights: Adjusted weight structure
            % target_dist, target_speed, coop_uavs, occlusion_level, collision_risk, altitude_error, circular_requirement
            
            % Adjust weights - main interface function
            uav=UAV(index);
            current_state=[uav.x,uav.y,uav.z];

            % 1. Calculate situation indicators
            target_dist = norm(current_state(1:2) - [tar.x, tar.y]);

            [~, ~,~,target_speed] = cal_Acceleration(tar.history_position(end-2:end,:));
            target_speed=target_speed(2);

            coop_uavs = obj.count_cooperative_uavs(uav, UAV);

            occlusion_level = obj.estimate_occlusion(current_state, tar, OBS);

            min_uav_dist = obj.find_min_uav_distance(current_state, UAV, index);
            % Calculate collision risk (closer distance means higher risk)
            collision_risk = max(0, 1 - min(min_uav_dist, uav.APF_distance)/uav.APF_distance); % Assuming safety distance 10 meters

            altitude_error = abs(current_state(3) - 150);

            circular_requirement = obj.calculate_circular_requirement(property, target_speed);
            
            % Ensure inputs are within range
            target_dist = min(max(target_dist, 0), 200);
            target_speed = min(max(target_speed, 0), 20);
            coop_uavs = min(max(coop_uavs, 0), 3);
            occlusion_level = min(max(occlusion_level, 0), 1);
            collision_risk = min(max(collision_risk, 0), 1);
            altitude_error = min(max(altitude_error, 0), 100);
            circular_requirement = min(max(circular_requirement, 0), 1);
            
            % Fuzzy inference
            input_vector = [target_dist, target_speed, coop_uavs, occlusion_level, collision_risk, altitude_error, circular_requirement];
            output_weights = evalfis(obj.fis, input_vector);
            
            % Build adjusted weight structure
            adjusted_weights = struct();
            adjusted_weights.track = 9.0 * output_weights(1);      % Target tracking weight
            adjusted_weights.altitude = 2.5 * output_weights(2);   % Altitude keeping weight
            adjusted_weights.collision = 4.0 * output_weights(3);  % Collision avoidance weight
            adjusted_weights.vision = 1.0 * output_weights(4);    % Vision obstacle weight
            adjusted_weights.energy = 0.5 * output_weights(5);    % Energy efficiency weight
            adjusted_weights.co_view = 1.0 * output_weights(6);   % Cooperative viewing angle weight
            adjusted_weights.velocity = 9.0 * output_weights(7);  % Velocity consistency weight
            adjusted_weights.circular = 0.5 * output_weights(8);   % Circular tracking weight
            
            % Debug output
            % fprintf('Extended MIMO fuzzy weight adjustment (7 inputs):\n');
            % fprintf('  Input: distance=%.1fm, speed=%.1fm/s, cooperative=%d\n', ...
            %     target_dist, target_speed, coop_uavs);
            % fprintf('        occlusion=%.2f, risk=%.2f, altitude error=%.1fm, circular requirement=%.2f\n', ...
            %     occlusion_level, collision_risk, altitude_error, circular_requirement);
            % fprintf('  Output weights: tracking=%.2f, altitude=%.2f, collision=%.2f, vision=%.2f\n', ...
            %     adjusted_weights.track, adjusted_weights.altitude, ...
            %     adjusted_weights.collision, adjusted_weights.vision);
            % fprintf('          energy=%.2f, cooperative=%.2f, velocity=%.2f, circular=%.2f\n', ...
            %     adjusted_weights.energy, adjusted_weights.co_view, ...
            %     adjusted_weights.velocity, adjusted_weights.circular);
        end
        
        function test_extended_scenarios(obj)
            % Test different scenarios of the extended system
            
            fprintf('=== Extended MIMO fuzzy system scenario testing (7 inputs) ===\n\n');
            
            % Scenario 1: Precise tracking scenario
            fprintf('Scenario 1: Precise tracking scenario (close distance extremely slow target)\n');
            weights = obj.adjust_weights(15, 0.5, 1, 0.1, 0.1, 5, 0.8);
            fprintf('Expected: extremely high tracking weight, high circular weight\n\n');
            
            % Scenario 2: High speed tracking scenario
            fprintf('Scenario 2: High speed tracking scenario (close distance extremely fast target)\n');
            weights = obj.adjust_weights(20, 9.8, 1, 0.1, 0.2, 8, 0.1);
            fprintf('Expected: high tracking weight, extremely high velocity consistency, low circular weight\n\n');
            
            % Scenario 3: High occlusion high risk scenario
            fprintf('Scenario 3: High occlusion high risk scenario\n');
            weights = obj.adjust_weights(50, 3.0, 2, 0.85, 0.9, 25, 0.5);
            fprintf('Expected: extremely high collision avoidance weight, extremely high vision weight, low tracking weight\n\n');
            
            % Scenario 4: Long distance energy-saving tracking
            fprintf('Scenario 4: Long distance energy-saving tracking\n');
            weights = obj.adjust_weights(180, 1.0, 0, 0.2, 0.1, 15, 0.7);
            fprintf('Expected: high energy efficiency weight, high circular weight, medium tracking weight\n\n');
            
            % Scenario 5: Multi-UAV cooperative precise tracking
            fprintf('Scenario 5: Multi-UAV cooperative precise tracking\n');
            weights = obj.adjust_weights(40, 2.0, 3, 0.3, 0.2, 10, 0.6);
            fprintf('Expected: high cooperative weight, high tracking weight, high circular weight\n\n');
            
            % Scenario 6: Extreme safety mode
            fprintf('Scenario 6: Extreme safety mode\n');
            weights = obj.adjust_weights(30, 4.0, 1, 0.95, 0.95, 90, 0.3);
            fprintf('Expected: extremely high safety weight, extremely low tracking and circular weight\n\n');
            
            % Scenario 7: Performance optimization scenario
            fprintf('Scenario 7: Performance optimization scenario\n');
            weights = obj.adjust_weights(25, 5.5, 1, 0.05, 0.05, 3, 0.1);
            fprintf('Expected: balanced weights, optimized performance\n\n');
            
            % Scenario 8: Adaptive circular tracking
            fprintf('Scenario 8: Adaptive circular tracking\n');
            weights = obj.adjust_weights(60, 1.5, 2, 0.4, 0.3, 20, 0.9);
            fprintf('Expected: high circular weight, high tracking weight, adaptive adjustment\n\n');
        end

        %% Helper function: calculate circular requirement
        function circular_requirement = calculate_circular_requirement(~, property, target_speed)
            % Calculate circular requirement (0-1)
            % Represents how much slower the target speed is compared to UAV minimum speed
            % The slower the target, the higher the circular requirement
            
            % UAV minimum speed
            uav_min_speed = property.uav.vel_lim(1); % UAV minimum speed
            uav_aver_speed= (property.uav.vel_lim(1)+property.uav.vel_lim(2))/2;
            
            if target_speed >= uav_min_speed
                % Target speed greater than or equal to UAV minimum speed, lower circular requirement
                % Linear decrease: when target speed equals UAV minimum speed, requirement is 0.5
                % When target speed equals maximum speed (10m/s), requirement is 0
                circular_requirement = max(0, 0.5 - (target_speed - uav_min_speed) / (uav_aver_speed - uav_min_speed) * 0.5);
            else
                % Target speed less than UAV minimum speed, higher circular requirement
                % Linear increase: when target speed equals 0, requirement is 1
                % When target speed equals UAV minimum speed, requirement is 0.5
                circular_requirement = min(1.0, 0.5 + (uav_min_speed - target_speed) / uav_min_speed * 0.5);
            end
            
            % Ensure within 0-1 range
            circular_requirement = max(0, min(1.0, circular_requirement));
        end

        function min_dist = find_min_uav_distance(~, current_state, UAV, index)
            % Find distance to nearest UAV
            min_dist = inf;
            for i = 1:size(UAV, 2)
                if i~=index % Exclude self
                    dist = norm(current_state(1:3) - [UAV(i).x, UAV(i).y, UAV(i).z]);
                    if dist < min_dist
                        min_dist = dist;
                    end
                end
            end
        end
        
        function occlusion = estimate_occlusion(obj, current_state, tar, OBS)
            % Simplified line-of-sight occlusion estimation
            % In practical applications, more complex geometric calculations should be used
            
            total_obstacles = size(OBS, 2);
            if total_obstacles == 0
                occlusion = 0;
                return;
            end
                        
            % Check each obstacle
            occlusion_factor = 0;
            for i = 1:total_obstacles
                % Calculate distance from obstacle to line of sight
                obstacle_pos = [OBS(i).x,OBS(i).x];
                dist_to_line = obj.point_to_line_distance(obstacle_pos, current_state(1:2), [tar.x, tar.y]);
                
                % If distance is less than obstacle radius, occlusion exists
                if dist_to_line < OBS(i).r
                    % Calculate occlusion degree (simplified model)
                    occlusion_factor = occlusion_factor + ...
                        min(1, OBS(i).r / (dist_to_line + eps));
                end
            end
            
            occlusion = min(1, occlusion_factor);
        end
    
        function dist = point_to_line_distance(~, point, line_start, line_end)
            % Calculate shortest distance from point to line
            line_vec = line_end - line_start;
            point_vec = point - line_start;
            line_len = norm(line_vec);
            line_unitvec = line_vec / (line_len + eps);
            
            % Projection length
            projection = dot(point_vec, line_unitvec);
            
            if projection < 0
                % Closest point is start point
                closest_point = line_start;
            elseif projection > line_len
                % Closest point is end point
                closest_point = line_end;
            else
                % Closest point on line
                closest_point = line_start + line_unitvec * projection;
            end
            
            dist = norm(point - closest_point);
        end

        function coop_uavs = count_cooperative_uavs(~, uav, UAV)
            % Count number of cooperative UAVs
            coop_uavs = 0;
            for i = 1:size(UAV,2)
                if i ~= uav.index && UAV(i).TAR_id == uav.TAR_id && UAV(i).TAR_id ~= 0
                    coop_uavs = coop_uavs + 1;
                end
            end
        end
    end
end

%% Test function
function test_extended_mimo_fis()
    % Test extended MIMO fuzzy system
    
    fprintf('=== Extended UAV path planning MIMO fuzzy weight system test (7 inputs) ===\n\n');
    
    % Create extended MIMO fuzzy system
    extended_fis = EnhancedUAVPathWeightFIS();
    
    % Display system information
    fprintf('System name: %s\n', extended_fis.fis.Name);
    fprintf('Number of inputs: %d\n', numel(extended_fis.fis.Inputs));
    fprintf('Number of outputs: %d\n', numel(extended_fis.fis.Outputs));
    fprintf('Number of rules: %d\n', numel(extended_fis.fis.Rules));
    fprintf('\n');
    
    % Test different scenarios
    extended_fis.test_extended_scenarios();
    
    % Performance testing
    fprintf('=== Performance testing ===\n');
    num_tests = 1000;
    tic;
    for i = 1:num_tests
        % Random input testing
        target_dist = rand() * 200;
        target_speed = rand() * 10;
        coop_uavs = rand() * 3;
        occlusion_level = rand();
        collision_risk = rand();
        altitude_error = rand() * 100;
        circular_requirement = rand();
        
        adjusted_weights = extended_fis.adjust_weights(...
            target_dist, target_speed, coop_uavs, occlusion_level, collision_risk, altitude_error, circular_requirement);
    end
    total_time = toc;
    
    fprintf('Average inference time: %.4f milliseconds\n', (total_time / num_tests) * 1000);
    fprintf('Testing completed!\n');
end

%% Plot function

function plot_fis(obj)

    % Visualize fuzzy system
    figure;
    subplot(2,2,1);
    plotmf(obj.fis, 'input', 1);
    title('Target proximity membership functions');
    
    subplot(2,2,2);
    plotmf(obj.fis, 'input', 5);
    title('Collision risk membership functions');
    
    subplot(2,2,3);
    plotmf(obj.fis, 'output', 4);
    title('Vision obstacle weight adjustment');
    
    subplot(2,2,4);
    plotmf(obj.fis, 'output', 5);
    title('Energy efficiency weight adjustment');
end