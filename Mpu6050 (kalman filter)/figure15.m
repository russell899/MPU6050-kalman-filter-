
% experiment6_noise_robustness_test.m
% 实验六：测试不同噪声等级下卡尔曼滤波鲁棒性

clc; clear;

%% 参数设置
noise_levels = [0, 3, 6, 9];  % 加速度角度噪声等级 (°)
dt = 0.01;
filename = 'six_aixs.csv';
data = readmatrix(filename);
AX = data(:,1) / 32768 * 16;
AY = data(:,2) / 32768 * 16;
AZ = data(:,3) / 32768 * 16;
GX = data(:,4) / 32768 * 2000;
GY = data(:,5) / 32768 * 2000;

N = length(AX);
Pitch_true = atan2d(AX, AZ);
Roll_true  = atan2d(AY, AZ);

%% 滤波器参数
A = [1 0 dt 0;
     0 1 0 dt;
     0 0 1 0;
     0 0 0 1];
H = [1 0 0 0;
     0 1 0 0];
Q = diag([0.05 0.05 0.1 0.1]);
R = diag([2 2]);

pitch_rmse_all = [];
roll_rmse_all  = [];

%% 遍历不同噪声等级
figure;
for i = 1:length(noise_levels)
    noise_level = noise_levels(i);
    rng(2024 + i);  % 保证每组不同
    % 添加噪声
    Pitch_noisy = Pitch_true + noise_level * randn(N,1);
    Roll_noisy  = Roll_true  + noise_level * randn(N,1);
    GX_noisy = GX + 5 * randn(N,1);
    GY_noisy = GY + 5 * randn(N,1);

    % 初始化状态
    x = [Pitch_noisy(1); Roll_noisy(1); GY_noisy(1); GX_noisy(1)];
    P = eye(4);
    x_est = zeros(N,2);

    for k = 2:N
        x(3) = GY_noisy(k);
        x(4) = GX_noisy(k);
        x = A * x;
        P = A * P * A' + Q;
        z = [Pitch_noisy(k); Roll_noisy(k)];
        y = z - H * x;
        S = H * P * H' + R;
        K = P * H' / S;
        x = x + K * y;
        P = (eye(4) - K * H) * P;
        x_est(k,:) = x(1:2);
    end

    % 误差计算
    pitch_rmse = sqrt(mean((x_est(:,1) - Pitch_true).^2));
    roll_rmse  = sqrt(mean((x_est(:,2) - Roll_true).^2));
    pitch_rmse_all(end+1) = pitch_rmse;
    roll_rmse_all(end+1) = roll_rmse;

    % 绘图
    subplot(length(noise_levels), 1, i);
    plot(Pitch_true, 'b-', 'LineWidth', 0.8, 'DisplayName', 'True Pitch');
    hold on;
    plot(Pitch_noisy, 'g-', 'LineWidth', 0.8, 'DisplayName', 'Noisy Pitch');
    plot(x_est(:,1), 'r-', 'LineWidth', 1.3, 'DisplayName', 'Kalman Pitch');
    title(sprintf('noise level %.1f° | Pitch RMSE=%.2f°', noise_level, pitch_rmse));
    ylabel('Pitch (°)');
    if i == length(noise_levels)
        xlabel('样本点');
    end
    legend; grid on;
end

sgtitle('kalman filter robustness test');

%% 输出汇总结果
fprintf("noise level vs Pitch RMSE：\n");
for i = 1:length(noise_levels)
    fprintf("Noise = %.1f° -> Pitch RMSE = %.3f°\n", noise_levels(i), pitch_rmse_all(i));
end
