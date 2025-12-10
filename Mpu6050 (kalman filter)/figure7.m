% pitch_1d_kalman.m
% 对 pitch 使用 1D 卡尔曼滤波器进行融合（加速度 + GY）
clc; clear;

filename = 'six_aixs.csv';
data = readmatrix(filename);
AX = data(:,1) / 32768 * 16;  % range coversion
AZ = data(:,3) / 32768 * 16;
GY = data(:,5) / 32768 * 2000;
dt = 0.01;
N = length(AX);

Pitch_acc = atan2d(AX, AZ);   % the output of it is angle
x = [Pitch_acc(1); GY(1)];    % extract the first element of pitch_acc
P = eye(2);                   % create an 2x2 Identity Matrix
A = [1 dt; 0 1];
H = [1 0]; 
Q = [0.01 0; 0 0.1]; %调大q较小滞后
R = 2;  %调小r可以减小滞后
pitch_est = zeros(N,1);

for k = 2:N
    %prediction
    x(2) = GY(k);                      
    x = A * x;                         % predict state
    P = A * P * A' + Q;                % predict error covariance
    y = Pitch_acc(k) - H * x;          % compute residual
    S = H * P * H' + R;                % Compute innovation covariance
    K = P * H' / S;                    % compute kalman gain

    %update
    x = x + K * y;                     % update state 
    P = (eye(2) - K * H) * P;          % update convariance
    pitch_est(k) = x(1);
end

figure;
plot(Pitch_acc, '--', 'DisplayName', 'Pitch from Acc');
hold on;
plot(pitch_est, 'r', 'LineWidth', 1.2, 'DisplayName', '1D Kalman Pitch');
ylabel('Pitch (°)'); 
xlabel('样本点'); 
title('Pitch 1D kalman filter');
legend;
grid on;
