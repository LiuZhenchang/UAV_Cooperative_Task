%*******************************************************************************************
% Class: GimbalWeightFIS
% Description: This class implements a fuzzy inference system (FIS) to adjust the weights for 
%              gimbal control in multi-UAV target tracking scenarios. It calculates optimal 
%              weight coefficients based on target characteristics, cooperative UAV information,
%              probability mass, and tracking quality to balance between target tracking,
%              area coverage, overlap avoidance, and motion smoothness.
% Input:       target_dist - Distance to target (0-200 meters)
% Input:       target_speed - Speed of target (0-10 m/s)
% Input:       coop_uavs - Number of cooperative UAVs (0-3)
% Input:       prob_mass - Target existence probability mass (0-1)
% Input:       tracking_quality - Tracking quality index (0-1)
% Output:      w_target - Weight for target in field of view (0-6.0)
% Output:      w_prob - Weight for high probability area coverage (0-3.0)
% Output:      w_overlap - Weight for field of view overlap penalty (0-2.0)
% Output:      w_smooth - Weight for motion smoothness (0-2.0)
%*******************************************************************************************


classdef GimbalWeightFIS
    properties
        fis
    end
    
    methods
        function obj = GimbalWeightFIS()
            % Constructor - create fuzzy inference system
            obj.fis = mamfis('Name', 'GimbalWeightAdjustment');
            obj = obj.setup_inputs();
            obj = obj.setup_outputs();
            obj = obj.setup_rules();
        end
        
        function obj = setup_inputs(obj)
            % === Input 1: Target proximity (0-200 meters) ===
            obj.fis = addInput(obj.fis, [0, 200], 'Name', 'target_proximity');
            obj.fis = addMF(obj.fis, 'target_proximity', 'trapmf', [0 0 20 60], 'Name', 'VS'); % Very Close
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [40 80 120], 'Name', 'S');  % Close
            obj.fis = addMF(obj.fis, 'target_proximity', 'trimf', [100 140 180], 'Name', 'M'); % Medium
            obj.fis = addMF(obj.fis, 'target_proximity', 'trapmf', [160 180 200 200], 'Name', 'L'); % Far
            
            % === Input 2: Target speed (0-10 m/s) ===
            obj.fis = addInput(obj.fis, [0, 10], 'Name', 'target_speed');
            obj.fis = addMF(obj.fis, 'target_speed', 'trapmf', [0 0 2 2.5], 'Name', 'VS'); % Very Slow
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [2 4 5.5], 'Name', 'S');  % Slow
            obj.fis = addMF(obj.fis, 'target_speed', 'trimf', [5 6.5 8], 'Name', 'M'); % Medium
            obj.fis = addMF(obj.fis, 'target_speed', 'trapmf', [7 9 10 10], 'Name', 'F'); % Fast
            
            % === Input 3: Number of cooperative UAVs (0-3) ===
            obj.fis = addInput(obj.fis, [0, 3], 'Name', 'cooperative_uavs');
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [0 0 0.5 1.5], 'Name', 'N'); % None
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trimf', [1 1.5 2.5], 'Name', 'F'); % Few
            obj.fis = addMF(obj.fis, 'cooperative_uavs', 'trapmf', [2 3 3 3], 'Name', 'M'); % Many
            
            % === Input 4: Target existence probability mass (0-1) ===
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'prob_mass');
            obj.fis = addMF(obj.fis, 'prob_mass', 'trapmf', [0 0 0.1 0.4], 'Name', 'L'); % Low
            obj.fis = addMF(obj.fis, 'prob_mass', 'trimf', [0.3 0.5 0.8], 'Name', 'M'); % Medium
            obj.fis = addMF(obj.fis, 'prob_mass', 'trapmf', [0.7 0.9 1 1], 'Name', 'H'); % High

            % === Input 5: Tracking quality index (0-1) ===
            obj.fis = addInput(obj.fis, [0, 1], 'Name', 'tracking_quality');
            obj.fis = addMF(obj.fis, 'tracking_quality', 'trapmf', [0 0 0.2 0.4], 'Name', 'Poor');
            obj.fis = addMF(obj.fis, 'tracking_quality', 'trimf', [0.3 0.5 0.7], 'Name', 'Fair');
            obj.fis = addMF(obj.fis, 'tracking_quality', 'trapmf', [0.6 0.8 1 1], 'Name', 'Good');
        end
        
        function obj = setup_outputs(obj)
            % === Output 1: Target weight in field of view (0-2.0) ===
            obj.fis = addOutput(obj.fis, [0, 2.0], 'Name', 'w_target');
            obj.fis = addMF(obj.fis, 'w_target', 'trapmf', [0 0.1 0.3 0.6], 'Name', 'VL'); % Very Low
            obj.fis = addMF(obj.fis, 'w_target', 'trimf', [0.4 0.7 1.0], 'Name', 'L'); % Low
            obj.fis = addMF(obj.fis, 'w_target', 'trimf', [0.8 1.2 1.5], 'Name', 'M'); % Medium
            obj.fis = addMF(obj.fis, 'w_target', 'trapmf', [1.3 1.7 2.0 2.0], 'Name', 'H'); % High
            
            % === Output 2: High probability area coverage weight (0-2.0) ===
            obj.fis = addOutput(obj.fis, [0, 2.0], 'Name', 'w_prob');
            obj.fis = addMF(obj.fis, 'w_prob', 'trapmf', [0 0.1 0.3 0.6], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'w_prob', 'trimf', [0.4 0.7 1.0], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'w_prob', 'trimf', [0.8 1.2 1.5], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'w_prob', 'trapmf', [1.3 1.7 2.0 2.0], 'Name', 'H');
            
            % === Output 3: Field of view overlap penalty weight (0-2.0) ===
            obj.fis = addOutput(obj.fis, [0, 2.0], 'Name', 'w_overlap');
            obj.fis = addMF(obj.fis, 'w_overlap', 'trapmf', [0 0.1 0.3 0.6], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'w_overlap', 'trimf', [0.4 0.7 1.0], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'w_overlap', 'trimf', [0.8 1.2 1.5], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'w_overlap', 'trapmf', [1.3 1.7 2.0 2.0], 'Name', 'H');

            % === Output 4: Smoothness weight (0-2.0) ===
            obj.fis = addOutput(obj.fis, [0, 2.0], 'Name', 'w_smooth');
            obj.fis = addMF(obj.fis, 'w_smooth', 'trapmf', [0 0.1 0.3 0.6], 'Name', 'VL');
            obj.fis = addMF(obj.fis, 'w_smooth', 'trimf', [0.4 0.7 1.0], 'Name', 'L');
            obj.fis = addMF(obj.fis, 'w_smooth', 'trimf', [0.8 1.2 1.5], 'Name', 'M');
            obj.fis = addMF(obj.fis, 'w_smooth', 'trapmf', [1.3 1.7 2.0 2.0], 'Name', 'H');
        end
        
        function obj = setup_rules(obj)
            % Rule base - based on expert knowledge
            rules = [
                        % === Rule group 1: High quality precise tracking ===
                        % Close distance + Slow speed + High tracking quality -> High target weight, medium smoothness
                        1 1 0 0 3 4 3 2 3 1 1;  % VS, VS, Good -> H, M, L, M
                        1 2 0 0 3 4 3 2 3 1 1;  % VS, S, Good -> H, M, L, M
                        2 1 0 0 3 4 3 2 3 1 1;  % S, VS, Good -> H, M, L, M
                        2 2 0 0 3 4 3 2 3 1 1;  % S, S, Good -> H, M, L, M
                        
                        % === Rule group 2: High speed target tracking ===
                        % Close distance + Fast speed -> High target weight, high smoothness (anti-jitter)
                        1 4 0 0 0 4 2 3 4 1 1;  % VS, F -> H, L, M, H
                        1 3 0 0 0 4 2 3 4 1 1;  % VS, M -> H, L, M, H
                        2 4 0 0 0 4 2 3 4 1 1;  % S, F -> H, L, M, H
                        2 3 0 0 0 4 2 3 4 1 1;  % S, M -> H, L, M, H
                        
                        % === Rule group 3: High probability area search ===
                        % Far distance + High probability mass -> High probability weight, medium smoothness
                        4 0 0 3 0 3 4 3 3 1 1;  % L, H -> M, H, M, M
                        3 0 0 3 0 3 4 3 3 1 1;  % M, H -> M, H, M, M
                        4 1 0 3 0 3 4 3 3 1 1;  % L, VS, H -> M, H, M, M
                        4 2 0 3 0 3 4 3 3 1 1;  % L, S, H -> M, H, M, M
                        
                        % === Rule group 4: Multi-UAV cooperative optimization ===
                        % Many UAVs + Medium tracking quality -> High overlap penalty, high smoothness
                        0 0 3 0 2 3 3 4 4 1 1;  % M, Fair -> M, M, H, H
                        0 0 2 0 2 3 3 4 4 1 1;  % F, Fair -> M, M, H, H
                        0 0 3 0 3 3 3 4 4 1 1;  % M, Good -> M, M, H, H
                        
                        % === Rule group 5: Tracking quality driven strategy ===
                        % Poor tracking quality -> Increase target weight, reduce smoothness (allow fast adjustment)
                        0 0 0 0 1 4 3 3 2 1 1;  % Poor -> H, M, M, L
                        
                        % Good tracking quality -> Maintain weights, medium smoothness
                        0 0 0 0 3 3 3 3 3 1 1;  % Good -> M, M, M, M
                        
                        % === Rule group 6: Probability mass driven strategy ===
                        % High probability mass -> Increase probability weight, medium smoothness
                        0 0 0 3 0 3 4 3 3 1 1;  % H -> M, H, M, M
                        
                        % Low probability mass -> Decrease probability weight, low smoothness (fast search)
                        0 0 0 1 0 3 2 3 2 1 1;  % L -> M, L, M, L
                        
                        % === Rule group 7: Cooperative number driven strategy ===
                        % Many cooperative UAVs -> Increase overlap penalty, high smoothness
                        0 0 3 0 0 3 3 4 4 1 1;  % M -> M, M, H, H
                        0 0 2 0 0 3 3 4 4 1 1;  % F -> M, M, H, H
                        
                        % No cooperative UAVs -> Decrease overlap penalty, low smoothness
                        0 0 1 0 0 3 3 1 2 1 1;  % N -> M, M, VL, L
                        
                        % === Rule group 8: Comprehensive balance strategy ===
                        % Medium condition combination -> Balanced weights
                        3 3 2 2 2 3 3 3 3 1 1;  % All medium -> M, M, M, M
                        
                        % === Rule group 9: Long distance low speed tracking ===
                        % Far distance + Low speed -> Medium target weight, high probability weight
                        4 1 0 0 0 3 4 3 3 1 1;  % L, VS -> M, H, M, M
                        4 2 0 0 0 3 4 3 3 1 1;  % L, S -> M, H, M, M
                        3 1 0 0 0 3 4 3 3 1 1;  % M, VS -> M, H, M, M
                        3 2 0 0 0 3 4 3 3 1 1;  % M, S -> M, H, M, M
                        
                        % === Rule group 10: Close distance high probability tracking ===
                        % Close distance + High probability -> High target weight, high probability weight
                        1 0 0 3 0 4 4 2 3 1 1;  % VS, H -> H, H, L, M
                        2 0 0 3 0 4 4 2 3 1 1;  % S, H -> H, H, L, M
                        
                        % === Rule group 11: Poor tracking quality recovery ===
                        % Poor tracking quality + Medium distance -> High target weight, low smoothness
                        3 0 0 0 1 4 3 3 2 1 1;  % M, Poor -> H, M, M, L
                        4 0 0 0 1 4 3 3 2 1 1;  % L, Poor -> H, M, M, L
                        
                        % === Rule group 12: High speed multi-UAV cooperation ===
                        % High speed + Many UAVs -> Medium target weight, high overlap penalty, high smoothness
                        0 4 3 0 0 3 3 4 4 1 1;  % F, M -> M, M, H, H
                        0 3 3 0 0 3 3 4 4 1 1;  % M, M -> M, M, H, H
                        
                        % === Rule group 13: Low probability multi-UAV search ===
                        % Low probability + Many UAVs -> Medium probability weight, high overlap penalty
                        0 0 3 1 0 3 3 4 3 1 1;  % M, L -> M, M, H, M
                        
                        % === Rule group 14: High quality cooperative tracking ===
                        % Good tracking quality + Many UAVs -> Balanced weights, high smoothness
                        0 0 3 0 3 3 3 3 4 1 1;  % M, Good -> M, M, M, H
                    ];
            
            obj.fis = addRule(obj.fis, rules);
        end
        
        function [w_target, w_prob, w_overlap, w_smooth] = adjust_weights(obj, target_dist, target_speed, coop_uavs, prob_mass, tracking_quality)
            % Adjust weights
            % Input:
            %   target_dist: Target distance (meters)
            %   target_speed: Target speed (meters/second)
            %   coop_uavs: Number of cooperative UAVs
            %   prob_mass: Target existence probability mass (0-1)
            %   tracking_quality: Tracking quality index (0-1)
            % Output:
            %   w_target: Weight of target in field of view
            %   w_prob: Weight of high probability area coverage
            %   w_overlap: Weight of field of view overlap penalty
            %   w_smooth: Motion smoothness weight
            
            % Ensure inputs are within range
            target_dist = min(max(target_dist, 0), 200);
            target_speed = min(max(target_speed, 0), 10);
            coop_uavs = min(max(coop_uavs, 0), 3);
            prob_mass = min(max(prob_mass, 0), 1);
            tracking_quality = min(max(tracking_quality, 0), 1);
            
            % Fuzzy inference
            weights = evalfis(obj.fis, [target_dist, target_speed, coop_uavs, prob_mass, tracking_quality]);
            
            % Output weights
            w_target = 3*weights(1);
            w_prob = 1.5*weights(2);
            w_overlap = 1*weights(3);
            w_smooth = 1.0 * weights(4);
            
        end
    end
end