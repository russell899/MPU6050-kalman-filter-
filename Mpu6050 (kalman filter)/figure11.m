
% compare_3d_kalman_coupled_vs_uncoupled.m
% 比较带耦合与不带耦合的3D卡尔曼滤波结果（Pitch + Roll）

clc; clear;

%% 读取数据
filename = 'six_aixs.csv';
data = readmatrix(filename);
AX = data(:,1) / 32768 * 16;
AY = data(:,2) / 32768 * 16;
AZ = data(:,3) / 32768 * 16;
GX = data(:,4) / 32768 * 2000;
GY = data(:,5) / 32768 * 2000;

dt = 0.01;
N = length(AX);
Pitch_acc = atan2d(AX, AZ);
Roll_acc  = atan2d(AY, AZ);

%% 参数设置
Q = diag([0.05 0.05 0.1 0.1]);
R = diag([2 2]);
H = [1 0 0 0;
     0 1 0 0];

%% 初始化状态
x_uncoupled = [Pitch_acc(1); Roll_acc(1); GY(1); GX(1)];
x_coupled   = x_uncoupled;
P_uncoupled = eye(4);
P_coupled   = eye(4);

pitch_uncoupled = zeros(N,1);
roll_uncoupled  = zeros(N,1);
pitch_coupled   = zeros(N,1);
roll_coupled    = zeros(N,1);

% 状态转移矩阵
A_uncoupled = [1 0 dt 0;
               0 1 0 dt;
               0 0 1 0;
               0 0 0 1];

A_coupled = [1 0.01 dt 0;
             0.01 1 0 dt;
             0 0 1 0;
             0 0 0 1];

%% 主循环
for k = 2:N
    % 当前角速度输入
    x_uncoupled(3) = GY(k);
    x_uncoupled(4) = GX(k);
    x_coupled(3) = GY(k);
    x_coupled(4) = GX(k);

    % ---- 无耦合 ----
    x_uncoupled = A_uncoupled * x_uncoupled;
    P_uncoupled = A_uncoupled * P_uncoupled * A_uncoupled' + Q;

    z = [Pitch_acc(k); Roll_acc(k)];
    y = z - H * x_uncoupled;
    S = H * P_uncoupled * H' + R;
    K = P_uncoupled * H' / S;
    x_uncoupled = x_uncoupled + K * y;
    P_uncoupled = (eye(4) - K * H) * P_uncoupled;

    pitch_uncoupled(k) = x_uncoupled(1);
    roll_uncoupled(k)  = x_uncoupled(2);

    % ---- 有耦合 ----
    x_coupled = A_coupled * x_coupled;
    P_coupled = A_coupled * P_coupled * A_coupled' + Q;

    y = z - H * x_coupled;
    S = H * P_coupled * H' + R;
    K = P_coupled * H' / S;
    x_coupled = x_coupled + K * y;
    P_coupled = (eye(4) - K * H) * P_coupled;

    pitch_coupled(k) = x_coupled(1);
    roll_coupled(k)  = x_coupled(2);
end

%% 绘图对比
figure;
subplot(2,1,1);
plot(Pitch_acc, ':', 'DisplayName', 'Pitch Acc');
hold on;
plot(pitch_uncoupled, 'b', 'DisplayName', 'Uncoupled KF');
plot(pitch_coupled, 'r', 'DisplayName', 'Coupled KF');
ylabel('Pitch (°)');
title('Pitch: Coupled vs Uncoupled');
legend; grid on;

subplot(2,1,2);
plot(Roll_acc, ':', 'DisplayName', 'Roll Acc');
hold on;
plot(roll_uncoupled, 'b', 'DisplayName', 'Uncoupled KF');
plot(roll_coupled, 'r', 'DisplayName', 'Coupled KF');
ylabel('Roll (°)'); xlabel('样本点');
title('Roll: Coupled vs Uncoupled');
legend; grid on;
