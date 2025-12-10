% roll_1d_kalman.m
% 对 roll 使用 1D 卡尔曼滤波器进行融合（加速度 + GX）

clc; clear;

filename = 'six_aixs.csv';
data = readmatrix(filename);
AY = data(:,2) / 32768 * 16;
AZ = data(:,3) / 32768 * 16;
GX = data(:,4) / 32768 * 2000;
dt = 0.01;
N = length(AY);

Roll_acc = atan2d(AY, AZ);
x = [Roll_acc(1); GX(1)];
P = eye(2);
A = [1 dt; 0 1];
H = [1 0];
Q = [0.01 0; 0 0.1];
R = 2;
roll_est = zeros(N,1);

for k = 2:N
    % prediction
    x(2) = GX(k);      
    x = A * x;
    P = A * P * A' + Q;

    % update
    y = Roll_acc(k) - H * x;
    S = H * P * H' + R;
    K = P * H' / S;
    x = x + K * y;
    P = (eye(2) - K * H) * P;
    roll_est(k) = x(1);
end

figure;
plot(Roll_acc, '--', 'DisplayName', 'Roll from Acc'); hold on;
plot(roll_est, 'r', 'LineWidth', 1.2, 'DisplayName', '1D Kalman Roll');
ylabel('Roll (°)'); xlabel('样本点'); title('Roll 1D kalman filter');
legend; grid on;
