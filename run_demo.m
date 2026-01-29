%% Add path
addpath Function_System;
addpath Function_Initiate;
addpath Function_Plot;
addpath Function_Communication;
addpath Function_Search;
addpath Function_Genetic_Algorithm;
addpath Function_Objective;
addpath Function_TA;
addpath Demo;

run('Demo/demo1')

%% Repeat the experiment and record the data.
% clear
% for i_repreat=1:10
%     run('Demo/demo1')
%     save(sprintf('result_%d.mat', i_repreat))
% end