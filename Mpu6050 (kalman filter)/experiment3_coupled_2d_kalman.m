
% experiment3_coupled_2d_kalman.m
% 实验三（带耦合版）：联合 2D 卡尔曼滤波器处理 Pitch + Roll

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

% 加入耦合项 α 和 β
alpha = 0.01; % roll 对 pitch 的耦合影响，1%的耦合影响符合实际，设置成0.1会太大导致发散和不能收敛，0代表无耦合
beta  = 0.01; % pitch 对 roll 的耦合影响

% 状态转移矩阵 A
A = [1 alpha dt 0;
     beta 1 0 dt;
     0 0 1 0;
     0 0 0 1];

% 观测矩阵 H（只观测角度）
H = [1 0 0 0;
     0 1 0 0];

Q = diag([0.05 0.05 0.1 0.1]);   % 过程噪声
R = diag([2 2]);                 % 观测噪声

x_est = zeros(N,2);

%% 主滤波循环
for k = 2:N
    % 用当前陀螺仪数据更新角速度状态
    x(3) = GY(k);  % pitch_rate
    x(4) = GX(k);  % roll_rate

    % prediction
    x = A * x;
    P = A * P * A' + Q;

    % update
    z = [Pitch_acc(k); Roll_acc(k)];
    y = z - H * x;
    S = H * P * H' + R;
    K = P * H' / S;
    x = x + K * y;
    P = (eye(4) - K * H) * P;

    x_est(k,:) = x(1:2);   % 把当前k的状态向量前两个元素存入矩阵第k行
end

%% 绘图
figure;
subplot(2,1,1);
plot(Pitch_acc, '--', 'DisplayName', 'Pitch from Acc');
hold on;
plot(x_est(:,1), 'r', 'LineWidth', 1.3, 'DisplayName', 'Coupled Kalman Pitch');
ylabel('Pitch (°)');
title('Pitch (联合耦合2D滤波器)');
legend; grid on;

subplot(2,1,2);
plot(Roll_acc, '--', 'DisplayName', 'Roll from Acc');
hold on;
plot(x_est(:,2), 'r', 'LineWidth', 1.3, 'DisplayName', 'Coupled Kalman Roll');
ylabel('Roll (°)');
xlabel('样本点');
title('Roll (联合耦合2D滤波器)');
legend; grid on;
