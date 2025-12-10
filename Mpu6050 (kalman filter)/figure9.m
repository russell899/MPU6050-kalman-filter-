
% experiment3_2d_kalman_pitch_roll.m
% 实验三：2D 卡尔曼滤波器对 pitch 和 roll 分别进行融合（角度 + 角速度）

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

%% 初始化 Pitch 滤波器（状态：[角度; 角速度]）
x_p = [Pitch_acc(1); GY(1)];
P_p = eye(2);
A = [1 dt; 0 1];
H = [1 0];
Q = [0.01 0; 0 0.1];
R = 2;
pitch_est = zeros(N,1);

%% 初始化 Roll 滤波器（状态：[角度; 角速度]）
x_r = [Roll_acc(1); GX(1)];
P_r = eye(2);
roll_est = zeros(N,1);

%% 滤波主循环
for k = 2:N
    % Pitch
    x_p(2) = GY(k);
    x_p = A * x_p;
    P_p = A * P_p * A' + Q;
    y = Pitch_acc(k) - H * x_p;
    S = H * P_p * H' + R;
    K = P_p * H' / S;
    x_p = x_p + K * y;
    P_p = (eye(2) - K * H) * P_p;
    pitch_est(k) = x_p(1);

    % Roll
    x_r(2) = GX(k);
    x_r = A * x_r;
    P_r = A * P_r * A' + Q;
    y = Roll_acc(k) - H * x_r;
    S = H * P_r * H' + R;
    K = P_r * H' / S;
    x_r = x_r + K * y;
    P_r = (eye(2) - K * H) * P_r;
    roll_est(k) = x_r(1);
end

%% 绘图
figure;
subplot(2,1,1);
plot(Pitch_acc, '--', 'DisplayName', 'Pitch from Acc');
hold on;
plot(pitch_est, 'r', 'LineWidth', 1.3, 'DisplayName', '2D Kalman Pitch');
ylabel('Pitch (°)'); title('Pitch 2D kalman filter');
legend; grid on;

subplot(2,1,2);
plot(Roll_acc, '--', 'DisplayName', 'Roll from Acc');
hold on;
plot(roll_est, 'r', 'LineWidth', 1.3, 'DisplayName', '2D Kalman Roll');
ylabel('Roll (°)'); xlabel('样本点');
title('Roll 2D kalman filter');
legend; grid on;
