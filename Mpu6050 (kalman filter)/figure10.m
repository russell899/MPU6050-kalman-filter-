
% experiment4_3d_kalman_pitch_roll_coupled.m
% 实验四（带耦合版）：3D 联合状态卡尔曼滤波，加入Pitch-Roll耦合

clc; clear;

%% 读取六轴数据
filename = 'six_aixs.csv';
data = readmatrix(filename);
AX = data(:,1) / 32768 * 16;
AY = data(:,2) / 32768 * 16;
AZ = data(:,3) / 32768 * 16;
GX = data(:,4) / 32768 * 2000;
GY = data(:,5) / 32768 * 2000;

dt = 0.01;
N = length(AX);

%% 加速度角度估计
Pitch_acc = atan2d(AX, AZ);
Roll_acc  = atan2d(AY, AZ);

%% 初始化联合状态：[pitch; roll; pitch_rate; roll_rate]
x = [Pitch_acc(1); Roll_acc(1); GY(1); GX(1)];
P = eye(4);

% 状态转移矩阵 A（加入耦合项 alpha, beta）
alpha = 0.01;
beta = 0.01;
A = [1 alpha dt 0;
     beta 1 0 dt;
     0 0 1 0;
     0 0 0 1];

% 观测矩阵 H
H = [1 0 0 0;
     0 1 0 0];

Q = diag([0.05 0.05 0.1 0.1]);
R = diag([2 2]);

x_est = zeros(N,2);

%% 主滤波循环
for k = 2:N
    % 当前陀螺仪角速度输入
    x(3) = GY(k);  % pitch_rate
    x(4) = GX(k);  % roll_rate

    % 预测
    x = A * x;
    P = A * P * A' + Q;

    % 更新
    z = [Pitch_acc(k); Roll_acc(k)];
    y = z - H * x;
    S = H * P * H' + R;
    K = P * H' / S;
    x = x + K * y;
    P = (eye(4) - K * H) * P;

    x_est(k,:) = x(1:2);
end

%% 绘图
figure;
subplot(2,1,1);
plot(Pitch_acc, '--', 'DisplayName', 'Pitch from Acc');
hold on;
plot(x_est(:,1), 'r', 'LineWidth', 1.3, 'DisplayName', 'Coupled Kalman Pitch');
ylabel('Pitch (°)');
title('Pitch 3D kalman（coupled）');
legend; grid on;

subplot(2,1,2);
plot(Roll_acc, '--', 'DisplayName', 'Roll from Acc');
hold on;
plot(x_est(:,2), 'r', 'LineWidth', 1.3, 'DisplayName', 'Coupled Kalman Roll');
ylabel('Roll (°)');
xlabel('样本点');
title('Roll 3D kalman（coupled）');
legend; grid on;
