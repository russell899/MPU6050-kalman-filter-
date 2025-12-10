clc; clear;

filename = 'six_aixs.csv';
data = readmatrix(filename);
AX = data(:,1) / 32768 * 16; %range conversion
AZ = data(:,3) / 32768 * 16;
GY = data(:,5) / 32768 * 2000;
dt = 0.01;
N = length(AX);

Pitch_acc = atan2d(AX, AZ);
x = [Pitch_acc(1); 0];      % 初始角度和角速度
P = eye(2);                 % 初始协方差
A = [1 dt; 0 1];            % 状态转移矩阵
H = [1 0];                  % 观测矩阵
Q = [0.01 0; 0 0.1];        % 过程噪声协方差
R = 2;                      % 观测噪声协方差

pitch_est = zeros(N,1);
pitch_est(1) = x(1);        % 保存初始值

for k = 2:N
    % Prediction
    x = A * x;
    P = A * P * A' + Q;

    % Update
    y = Pitch_acc(k) - H * x;
    S = H * P * H' + R;
    K = P * H' / S;
    x = x + K * y;
    P = (eye(2) - K * H) * P;

    pitch_est(k) = x(1);
end

figure;
plot(Pitch_acc, '--', 'DisplayName', 'Pitch from Acc'); hold on;
plot(pitch_est, 'r', 'LineWidth', 1.2, 'DisplayName', '1D Kalman Pitch');
ylabel('Pitch (°)'); xlabel('样本点'); title('Pitch 1D Kalman Filter');
legend; grid on;
