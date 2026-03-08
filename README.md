# 双旋翼无人机 PPO 控制仿真项目

本项目基于 MATLAB/Simulink 对双旋翼无人机（Bicopter）进行仿真控制。**PPO（近端策略优化）强化学习算法替代了传统控制器中的轨迹控制与位置控制部分**，姿态控制依然采用 PID 实现。系统支持 PPO+PID 或纯 PID+PID 两种控制模式，并内置参考轨迹生成装置。

---

## 项目结构

| 模块             | 说明                                                         |
|------------------|--------------------------------------------------------------|
| 轨迹控制 / 位置控制 | **PPO** 或 **PID**（通过开关选择）                             |
| 姿态控制         | **PID**（可切换其他：STSC、ADRC、模糊等）                       |
| 参考轨迹         | 悬停、圆周、八字，由 `Trajectory` 选择                         |

---

## 环境要求

- MATLAB R2019b 或更高版本
- Simulink
- Reinforcement Learning Toolbox
- Simscape Multibody（用于机械仿真）

---

## 快速开始

1. 将项目下载到本地
2. 在 MATLAB 中切换到项目所在目录（`Bicopter-master`）
3. 运行 `Sim_Script.m`

---

## 一、开关配置说明

### 1.1 控制模式开关 `controller_source`

选择**轨迹/位置控制**由谁完成：

| 取值   | 含义       | 说明                         |
|--------|------------|------------------------------|
| `PPO`  | PPO + PID  | 位置控制用 PPO，姿态控制用 PID |
| `PID`  | PID + PID  | 轨迹与姿态均用 PID 控制       |

**修改位置**（`Sim_Script.m` 约 167 行）：

```matlab
controller_source = PPO;   % PPO + PID
% controller_source = PID; % PID + PID
```

### 1.2 轨迹选择 `Trajectory`

选择参考轨迹类型，决定仿真时的期望轨迹：

| 取值       | 常量        | 说明   |
|------------|-------------|--------|
| 悬停       | `Hover = 1` | 定点悬停 |
| 圆周       | `Circle = 2`| 圆周轨迹 |
| 八字       | `Figure_8 = 3` | 八字轨迹 |

**修改位置**（`Sim_Script.m` 约 174–176 行）：

```matlab
% Trajectory = Hover;
% Trajectory = Circle;
Trajectory = Figure_8;
```

### 1.3 PID 轨迹参数 `PID_trajectory`

当使用 **PID 模式** 时，该变量指定 PID 位置控制器的参考轨迹类型，需与 `Trajectory` 保持一致。

**修改位置**（`Sim_Script.m` 约 159–161 行）：

```matlab
% PID_trajectory = PID_Hover;
% PID_trajectory = PID_circle;
PID_trajectory = PID_Figure_8;
```

### 1.4 训练模式开关 `train_mode`

| 取值   | 含义   |
|--------|--------|
| `true` | 训练模式：训练 PPO agent |
| `false`| 测试模式：加载已训练 agent 进行仿真 |

**修改位置**（`Sim_Script.m` 约 371–372 行）：

```matlab
train_mode = true;   % 训练
% train_mode = false; % 测试
```

### 1.5 仿真可视化 `sim_editor`

| 取值   | 含义                           |
|--------|--------------------------------|
| `true` | 打开 SimMechanics 3D 显示机身  |
| `false`| 不显示 3D（**训练时建议关闭**） |

**修改位置**（`Sim_Script.m` 约 241 行）：

```matlab
sim_editor = false;  % 训练时建议 false
```

---

## 二、轨迹与 Environment / Agent 对应关系

选择某一轨迹时，必须使用**对应的 RL 环境和 Agent**：

| 轨迹 | Agent    | RL 环境块路径                     | 说明         |
|------|----------|-----------------------------------|--------------|
| 悬停 | agent1   | `Control_v2/.../RL Agent`         | 悬停 reward  |
| 圆周 | agent2   | `Control_v2/.../RL Agent1`        | 圆周 reward  |
| 八字 | agent3   | `Control_v2/.../RL Agent2`        | 八字 reward  |

### 2.1 设置 RL 环境

**修改位置**（`Sim_Script.m` 约 52–60 行）：

```matlab
% 悬停
% env = rlSimulinkEnv('Control_v2', agentBlk1, obsInfo, actInfo);

% 圆周
% env = rlSimulinkEnv('Control_v2', agentBlk2, obsInfo, actInfo);

% 八字
env = rlSimulinkEnv('Control_v2', agentBlk3, obsInfo, actInfo);
```

### 2.2 训练时指定 Agent 和保存

训练时，根据轨迹选择要训练的 agent：

```matlab
% 悬停
% env = rlSimulinkEnv('Control_v2', agentBlk1, obsInfo, actInfo);
% trainingStats1 = train(agent1, env, trainOpts);
% save('agent1.mat','agent1');

% 圆周
% env = rlSimulinkEnv('Control_v2', agentBlk2, obsInfo, actInfo);
% trainingStats2 = train(agent2, env, trainOpts);
% save('agent2.mat','agent2');

% 八字
env = rlSimulinkEnv('Control_v2', agentBlk3, obsInfo, actInfo);
trainingStats3 = train(agent3, env, trainOpts);
save('agent3.mat','agent3');
```

### 2.3 测试时加载对应 Agent

测试时需加载与当前轨迹对应的 agent：

```matlab
% 悬停
% load('agent1.mat', 'agent1');
% experience = sim(env, agent1, testOpts);

% 圆周
% load('agent2.mat', 'agent2');
% experience = sim(env, agent2, testOpts);

% 八字
load('agent3.mat', 'agent3');
experience3 = sim(env, agent3, testOpts);
```

---

## 三、模型中模块的注释与启用

### 3.1 姿态控制器选择 `method`

**脚本自动根据 `method` 启用对应姿态控制器**，未选中的控制器会被注释掉。

可选控制器：

- `PID_controller` (1)
- `STSC_controller` (2) - Super Twisting 滑模
- `LADRC_controller` (3) - 线性 ADRC
- `NLADRC_controller` (4) - 非线性 ADRC
- `fuzzy_logic` (5) - 模糊控制
- `ADRC_SEP` (6)
- `ADRC_Kalman` (7)

**修改位置**（`Sim_Script.m` 约 234 行）：

```matlab
method = PID_controller;
% method = STSC_controller;
% method = LADRC_controller;
% ...
```

### 3.2 手动在 Simulink 中注释模块

在 Simulink 中：

1. 右键目标模块
2. 选择 **Format → Comment Out** 注释
3. 选择 **Format → Uncomment** 取消注释

脚本中则通过 `set_param(..., 'commented', 'on'/'off')` 控制。

---

## 四、PPO 训练流程

### 4.1 训练前设置

1. `controller_source = PPO`
2. `Trajectory` 选择要训练的轨迹（如 `Figure_8`）
3. `PID_trajectory` 与 `Trajectory` 一致
4. `train_mode = true`
5. `sim_editor = false`（避免训练卡顿或崩溃）
6. 选择对应的 `env`（如 agentBlk3）并取消对应 agent 的 load/train 注释

### 4.2 加载或创建 Agent

在 `Sim_Script.m` 中按轨迹选择加载或创建 agent，例如八字：

```matlab
if exist('agent3.mat', 'file')
    load('agent3.mat','agent3');
    % 可选：调整已训练 agent 的超参数
else
    agent3 = rlPPOAgent(actor, critic, agentOpts);
end
```

### 4.3 重要提醒

> 训练完成后，**务必把 agent 的 load/创建代码保留，并注释掉或删除重新创建 agent 的代码**，否则下次运行会覆盖已训练模型。

---

## 五、参考位置生成装置

Simulink 模型中包含参考轨迹生成模块，根据 `Trajectory` 和 `PID_trajectory` 输出 `(x_ref, y_ref, z_ref)`：

- **悬停**：固定点
- **圆周**：圆心和半径可调
- **八字**：两段半圆拼接

这些参考点作为 PPO 或 PID 位置控制器的期望输入。

---

## 六、推荐使用流程

| 场景       | 操作步骤概览                                                                 |
|------------|------------------------------------------------------------------------------|
| 首次训练八字 | 选 `Trajectory=Figure_8` → `env=agentBlk3` → `train_mode=true` → `sim_editor=false` → 取消 agent3 的训练与 load 注释 |
| 测试已训练 agent | `train_mode=false` → 选对应 `env` →  load 对应 agent → 运行 `sim`           |
| 纯 PID 仿真 | `controller_source=PID` → 设置 `Trajectory`、`PID_trajectory` → 直接运行     |

---

## 七、其他说明

### 欧拉角来源 `euler_source`

- `1`：由“四元数转旋转”块计算
- `2`：由角速度积分得到

### 角度/平面控制 `method_angle_plane_sw`

- `angle_sw`：欧拉角控制
- `plane_sw`：XY 平面位置控制（本 PPO 项目常用）

### 滤波与噪声

低通滤波器、噪声等参数在 `Sim_Script.m` 中可调，用于模拟真实传感器与电机特性。

---

## 文件说明

| 文件/目录       | 说明                          |
|-----------------|-------------------------------|
| `Sim_Script.m`  | 主脚本：开关、训练、仿真逻辑    |
| `Control_v2.slx`| Simulink 控制模型             |
| `bicopter_sim/` | SimMechanics 机体模型与数据   |
| `agent*.mat`    | 训练得到的 PPO agent 文件     |
