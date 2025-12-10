
% experiment5_noise_added_kalman.m
% 实验五：加噪声后，使用卡尔曼滤波器进行去噪处理（3D联合滤波器）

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

%% 原始加速度估计
Pitch_acc = atan2d(AX, AZ);
Roll_acc  = atan2d(AY, AZ);

%% 添加人工噪声
noise_level_angle = 3;  % 加到加速度估计（角度）的高斯噪声幅度 (单位°)
noise_level_gyro  = 10; % 加到角速度的高斯噪声幅度 (单位°/s)

rng(2024);  % 固定随机种子，方便复现
Pitch_acc_noisy = Pitch_acc + noise_level_angle * randn(N,1);
Roll_acc_noisy  = Roll_acc + noise_level_angle * randn(N,1);
GX_noisy = GX + noise_level_gyro * randn(N,1);
GY_noisy = GY + noise_level_gyro * randn(N,1);

%% 初始化联合状态：[pitch; roll; pitch_rate; roll_rate]
x = [Pitch_acc_noisy(1); Roll_acc_noisy(1); GY_noisy(1); GX_noisy(1)];
P = eye(4);

A = [1 0 dt 0;
     0 1 0 dt;
     0 0 1 0;
     0 0 0 1];

H = [1 0 0 0;
     0 1 0 0];

Q = diag([0.05 0.05 0.1 0.1]);
R = diag([2 2]);

x_est = zeros(N,2);

%% 滤波主循环
for k = 2:N
    % 当前 noisy 陀螺仪角速度输入
    x(3) = GY_noisy(k);
    x(4) = GX_noisy(k);

    % 预测
    x = A * x;
    P = A * P * A' + Q;

    % 更新
    z = [Pitch_acc_noisy(k); Roll_acc_noisy(k)];
    y = z - H * x;
    S = H * P * H' + R;
    K = P * H' / S;
    x = x + K * y;
    P = (eye(4) - K * H) * P;

    x_est(k,:) = x(1:2);
end

%% 绘图
%% 绘图（新版：噪声曲线绿色实线）
figure;
subplot(2,1,1);
plot(Pitch_acc, 'b-', 'LineWidth', 1.0, 'DisplayName', 'True Pitch');
hold on;
plot(Pitch_acc_noisy, 'g-', 'LineWidth', 1.0, 'DisplayName', 'Noisy Pitch');
plot(x_est(:,1), 'r-', 'LineWidth', 1.3, 'DisplayName', 'Kalman Pitch');
ylabel('Pitch (°)');
title('Pitch denoise');
legend; grid on;

subplot(2,1,2);
plot(Roll_acc, 'b-', 'LineWidth', 1.0, 'DisplayName', 'True Roll');
hold on;
plot(Roll_acc_noisy, 'g-', 'LineWidth', 1.0, 'DisplayName', 'Noisy Roll');
plot(x_est(:,2), 'r-', 'LineWidth', 1.3, 'DisplayName', 'Kalman Roll');
ylabel('Roll (°)');
xlabel('样本点');
title('Roll denoise');
legend; grid on;
