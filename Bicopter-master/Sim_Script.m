clear all;
close all;
clc;
warning('off')

%% setup_path
bicopter_path = strcat(pwd,'\bicopter_sim\Bicopter_DataFile14.m');
file_name = strcat(pwd,'\Control_v2');
%% Configurations:
time_delay = 1e-6;
step_size = '0.001';
Stop_time = '10.0';
Step_size = step_size;
Copter = init_Copter_sim(Stop_time,step_size,'normal','1e-3','off','off','Fixed-step','FixedStepDiscrete');
%% Attitude & altitude control , position control parameters:
angle_sw = 1;
plane_sw = 2;
%% controllers
PID_controller = 1;
STSC_controller = 2;
LADRC_controller = 3;
NLADRC_controller = 4;
fuzzy_logic = 5;
ADRC_SEP = 6;
ADRC_Kalman = 7;
% initialization:
PID_VAL_SEP = init_pid_val_sep();
STSC_VAL = init_STSC_val();
[K,L,b,C] = init_ADRC_val();
[NLADRC_VAL,r,mult_obs,epsi] = init_Non_Linear_ADRC_val();
fuzzy_controller = init_fuzzy_controller();
% for adrc with conventional estimator:
[b_sep,wc_sep,wo_sep,eps_sep] = get_adrc_sep();
% for adrc with kalman
%[b_sep,wc_sep,wo_sep,eps_sep] = get_adrc_sep_kalman();

%% Saturations and Controller polarity:
sat_max = [7;7;0.3;0.3];
sat_min = [0;0;-0.3;-0.3];
polarity = [-1;1;1;1];

%% ========== PPO Agent 初始化 ==========
%设置全局随即种子，提高复现可能性
rng(42);

% 定义观测空间
obsInfo = rlNumericSpec([7 1]);

% 定义动作空间
actInfo = rlNumericSpec([4 1]);

% 创建 RL 环境接口
% agentBlk1 = 'Control_v2/System/Reinforcement Learning/RL Agent';
agentBlk2 = 'Control_v2/System/Reinforcement Learning/RL Agent1';
% agentBlk3 = 'Control_v2/System/Reinforcement Learning/RL Agent2';

% 单独训练的时候用的，别用这个
% env = rlSimulinkEnv('Control_v2', agentBlk1, obsInfo, actInfo);
env = rlSimulinkEnv('Control_v2', agentBlk2, obsInfo, actInfo);
% env = rlSimulinkEnv('Control_v2', agentBlk3, obsInfo, actInfo);

% 用这个
% env = rlSimulinkEnv('Control_v2', ...
%     {agentBlk1, agentBlk2, agentBlk3}, ...
%     {obsInfo, obsInfo, obsInfo}, ...
%     {actInfo, actInfo, actInfo});

% ==== 观测值和动作信息 ====
obsDim = 7;      % 输入观测维度
actDim = 4; %圆周输出动作维度
numHidden = 256; % 隐藏层大小

% Actor

commonLayers = [
    featureInputLayer(obsDim, 'Normalization', 'none', 'Name', 'obs_input')
    fullyConnectedLayer(numHidden, 'Name', 'fc1')
    reluLayer('Name', 'relu1')
    fullyConnectedLayer(numHidden, 'Name', 'fc2')
    reluLayer('Name', 'relu2')
    fullyConnectedLayer(numHidden, 'Name', 'fc3')
    reluLayer('Name', 'relu3')
];

meanPath = [
    fullyConnectedLayer(numHidden, 'Name', 'fc_mean')
    reluLayer('Name', 'relu_mean')
    fullyConnectedLayer(actDim, 'Name', 'Mean_output')
    tanhLayer('Name', 'Mean_tanh') 
];

stdPath = [
    fullyConnectedLayer(numHidden, 'Name', 'fc_std')
    reluLayer('Name', 'relu_std')
    fullyConnectedLayer(actDim, 'Name', 'Std_output')
    softplusLayer('Name', 'Std_softplus') 
];

actorNet = layerGraph(commonLayers);
actorNet = addLayers(actorNet, meanPath);
actorNet = addLayers(actorNet, stdPath);
actorNet = connectLayers(actorNet, 'relu3', 'fc_mean');  
actorNet = connectLayers(actorNet, 'relu3', 'fc_std');  

% Critic
criticLayers = [
    featureInputLayer(obsDim, 'Normalization', 'none', 'Name', 'obs_input')
    fullyConnectedLayer(numHidden, 'Name', 'fc1')
    reluLayer('Name', 'relu1')
    fullyConnectedLayer(numHidden, 'Name', 'fc2')
    reluLayer('Name', 'relu2')
    fullyConnectedLayer(numHidden, 'Name', 'fc3')
    reluLayer('Name', 'relu3')
    fullyConnectedLayer(1, 'Name', 'value_output') 
];
criticNet = layerGraph(criticLayers);

% Actor  Critic

actor = rlContinuousGaussianActor(actorNet, obsInfo, actInfo, ...
    'ObservationInputNames', 'obs_input', ...
    'ActionMeanOutputNames', 'Mean_tanh', ...
    'ActionStandardDeviationOutputNames', 'Std_softplus');

critic = rlValueFunction(criticNet, obsInfo, 'ObservationInputNames', 'obs_input');

% % 保存 Actor 网络图
% figure
% plot(actorNet)
% title('Actor Network Structure')
% saveas(gcf, 'ActorNetwork.png')  % 或者 'ActorNetwork.pdf'
% 
% % 保存 Critic 网络图
% figure
% plot(criticNet)
% title('Critic Network Structure')
% saveas(gcf, 'CriticNetwork.png')


%% ==== 创建 PPO Agent ====
agentOpts = rlPPOAgentOptions(...
    'SampleTime', 0.01,...
    'ExperienceHorizon', 1024,...
    'ClipFactor', 0.2,...
    'EntropyLossWeight', 0.03,...
    'ActorOptimizerOptions', rlOptimizerOptions('LearnRate', 1e-4, 'GradientThreshold', 1), ...
    'CriticOptimizerOptions', rlOptimizerOptions('LearnRate', 1e-3, 'GradientThreshold', 1), ...
    'MiniBatchSize', 64,...
    'NumEpoch', 6,...
    'AdvantageEstimateMethod', 'gae',...
    'GAEFactor', 0.95,...
    'DiscountFactor', 0.99,...
    'NormalizedAdvantageMethod', 'current'...   % ✅ 使用这个字段
);
%% choose PID trojectory
PID_Hover = 1;
PID_circle = 2;
PID_Figure_8 = 3;
% PID_trajectory = PID_Hover;
% PID_trajectory = PID_circle;
PID_trajectory = PID_Figure_8;

%% choose controller
PPO = 1;
PID = 2;

% controller_source = PPO;
controller_source = PID;

%% choose trajectory
Hover = 1;
Circle = 2;
Figure_8 = 3;
% Trajectory = Hover;
% Trajectory = Circle;
Trajectory = Figure_8;

%% load agent
% 重要提醒：当你训练好一个模型，请你注释掉这一部分，否则将重新来过，这是何种血与泪的教训

% agent1 = rlPPOAgent(actor, critic, agentOpts);
% agent2 = rlPPOAgent(actor, critic, agentOpts);
% agent3 = rlPPOAgent(actor, critic, agentOpts);

% 悬停
% if exist('agent1.mat', 'file')
%     
%     load('agent1.mat','agent1');
% else
%     agent1 = rlPPOAgent(actor, critic, agentOpts);
% end
%% 圆周
% if exist('agent2.mat', 'file')
% %     load('agent2.mat','agent2');
%     load('agent2_improved.mat','agent2');
%     agent2.AgentOptions.ExperienceHorizon = 2048;
%     agent2.AgentOptions.MiniBatchSize = 2048;
%     agent2.AgentOptions.NumEpoch = 20;
%     agent2.AgentOptions.ClipFactor = 0.15;
%     agent2.AgentOptions.EntropyLossWeight = 0.003;
%     agent2.AgentOptions.ActorOptimizerOptions.LearnRate = 1e-4;
%     agent2.AgentOptions.CriticOptimizerOptions.LearnRate = 1e-3;
% else
%     agent2 = rlPPOAgent(actor, critic, agentOpts);
% end
% 八字
% if exist('agent3.mat', 'file')
%     
%     load('agent3.mat','agent3');
%     agent3.AgentOptions.ClipFactor = 0.1;
%     agent3.AgentOptions.EntropyLossWeight = 0.001;
%     agent3.AgentOptions.ActorOptimizerOptions.LearnRate = 5e-6;
%     agent3.AgentOptions.CriticOptimizerOptions.LearnRate = 1e-5;
% else
%     agent3 = rlPPOAgent(actor, critic, agentOpts);
% end

%% ========== 配置训练参数 ==========
trainOpts = rlTrainingOptions(...
    'MaxEpisodes', 1000,...                  % 最大训练回合数
    'MaxStepsPerEpisode', 1200,...           % 每回合最大步数
    'ScoreAveragingWindowLength', 200,...    % 奖励平均窗口长度
    'StopTrainingCriteria', 'AverageReward',...  % 停止训练条件
    'StopTrainingValue', 5000,...             % 停止训练阈值
    'SaveAgentCriteria', 'EpisodeReward',...  % 保存模型条件
    'SaveAgentValue', 4000,...               % 保存模型阈值
    'SaveAgentDirectory', 'circle_models',...  % 模型保存路径
    'Plots', 'training-progress',...         % 显示训练进度
    'Verbose', true...                      % 关闭详细日志
);

%% choose control method

method = PID_controller;
% method = STSC_controller;
% method = LADRC_controller;
%method = ADRC_SEP;
%method = fuzzy_logic;
%method = ADRC_Kalman;

sim_editor = true; % if true, show bicopter body during simulation

% euler angle control or XY control:
%method_angle_plane_sw = angle_sw; % = plane_sw
method_angle_plane_sw = plane_sw;

% choose euler source: 1 : euler from "quaternions to rotation block",
% 2: euler calculated from angular velocity
euler_source = 1;

% Constants:
freq_cut_angvel_phi = 75;
freq_cut_angvel_theta = 50; % 100 hz 
freq_cut_angvel_psi = 75;
N_phi = 0.01;
S_phi = 0.001; % = 1/100*2*pi/f_max 
N_theta = 0.01;
S_theta = S_phi;
N_psi = 0.01;
S_psi = S_phi;
Noise_gain = 1; % 0.01
V_phi = 0.01; % the variance of the noise
V_theta = 0.01;
V_psi = 0.01;
C_air = 0.0025;

% for scope:
Y_max_phi = 0.35;
Y_min_phi = - 0.05;
Y_max_theta = 0.35;
Y_min_theta = - 0.05;
Y_max_psi = 1.1;
Y_min_psi = -0.2;

% references:
X_ref = 1;
Y_ref = 1;
Z_ref = 1;


% filtering the derivative :
d_f_phi = 100;
d_f_z = 100;
d_f_theta = 10;
d_f_psi = 25;
%%
copter_mass = 0.482; % kg
l = 0.135;
h = 0.06;
Ixx = 0.002290766613;
Iyy = 0.000718997653;
Izz = 0.002561189230;
g = 9.81;


copter_path = '\bicopter_sim';
%% limits for tuning:
[Para_min,Para_max] = parameters_min_max();
[State_step,State_3tau_max,State_3tau_min,State_over] = req_response();
%% 
open_system('Control_v2.slx');
model_wrk = get_param(bdroot, 'modelworkspace');
controllers = ["Control_v2/System/Attitude Controller/Controller/PID_Controller","Control_v2/System/Attitude Controller/Controller/super_twisting_controller1","Control_v2/System/Attitude Controller/Controller/ADRC_controller","Control_v2/System/Attitude Controller/Controller/NonLinearADRC","Control_v2/System/Attitude Controller/Controller/fuzzy logic","Control_v2/System/Attitude Controller/Controller/ADRC_SEP","Control_v2/System/Attitude Controller/Controller/ADRC_Kalman"];
for i =1:length(controllers)
    set_param(controllers(i),'commented','on')
end
set_param(controllers(method),'commented','off')

if sim_editor
    set_param('Control_v2','SimMechanicsOpenEditorOnUpdate','on');
    cd 'bicopter_sim' ; % change path before running the simulation:
    
else
    set_param('Control_v2','SimMechanicsOpenEditorOnUpdate','off');
end
mux_bicopter = get_param('Control_v2/System/Bicopter_Mux','PortHandles');


angle_plane_sw = get_param('Control_v2/System/angle_plane_sw','PortHandles');
mux_angle_ref_angle = get_param('Control_v2/System/angle_ref_angle','PortHandles');
mux_plane_ref_angle = get_param('Control_v2/System/plane_ref_angle','PortHandles');

model_wrk.FileName = bicopter_path;
set_param('Control_v2/System/Bicopter','commented','off');
set_param('Control_v2/System/Bicopter_Mux','commented','off');

try
  add_line('Control_v2',mux_bicopter.Outport(1),sw.Inport(2));
catch exception
  fprintf('already done\n');
end
try
  delete_line('Control_v2',mux_tricopter.Outport(1),sw.Inport(3));
catch exception
  fprintf('already done\n');
end

try
  delete_line('Control_v2',mux_m_tricopter.Outport(1),sw.Inport(4));
catch exception
  fprintf('already done\n');
end

if method_angle_plane_sw == angle_sw
    try
        delete_line('Control_v2/System',mux_plane_ref_angle.Outport(1),angle_plane_sw.Inport(3));
    catch
        fprintf('already done\n');
    end
    try
        add_line('Control_v2/System',mux_angle_ref_angle.Outport(1),angle_plane_sw.Inport(2));
    catch
        fprintf('already done\n');
    end
    
else
    try
        delete_line('Control_v2/System',mux_angle_ref_angle.Outport(1),angle_plane_sw.Inport(2));
    catch
        fprintf('already done\n');
    end
    try
        add_line('Control_v2/System',mux_plane_ref_angle.Outport(1),angle_plane_sw.Inport(3));
    catch
        fprintf('already done\n');
    end
end
reload(model_wrk);% to save the new file name to model workspace

%% 训练模式开关
% train_mode = true; % true-训练模式 false-测试模式
train_mode = false;

if train_mode
    % 执行训练流程
%     trainingStats1 = train(agent1, env, trainOpts);
%     save('../agent1.mat','agent1');
%     trainingStats2 = train(agent2, env, trainOpts);
%     save('../agent2_improved.mat', 'agent2');
    trainingStats3 = train(agent3, env, trainOpts);
    save('../agent3.mat','agent3');
else
    % 训练后测试
    % 测悬停
%     load('../agent1.mat', 'agent1');
%     testOpts = rlSimulationOptions('MaxSteps',1100);
%     experience = sim(env, agent1, testOpts);
% %     测圆周
%     load('../agent2.mat', 'agent2');
%     testOpts = rlSimulationOptions('MaxSteps',2000);
%     experience = sim(env, agent2, testOpts);
%     测八字
    load('../agent3.mat', 'agent3');
    testOpts = rlSimulationOptions('MaxSteps',1200);
    experience3 = sim(env, agent3, testOpts);

end

%%