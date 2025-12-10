% Experiment 5: Comparison of Attitude Estimation With and Without Kalman Filter
% This script compares raw accelerometer-based pitch and roll vs filtered output
% using a 1D Kalman filter.

% Load MPU6050 data: [ax, ay, az, gx, gy, gz]
data = readmatrix('six_aixs.csv');
ax = data(:,1); ay = data(:,2); az = data(:,3);
gx = data(:,4); gy = data(:,5);  % in deg/s

% Sampling time
dt = 0.01;

% Initial pitch and roll from accelerometer
pitch_acc = atan2(ay, sqrt(ax.^2 + az.^2)) * 180 / pi;
roll_acc  = atan2(-ax, az) * 180 / pi;

% Initialize Kalman filter variables
Q_angle = 0.001; Q_bias = 0.003; R_measure = 0.03;

pitch = pitch_acc(1); bias_pitch = 0;
roll  = roll_acc(1);  bias_roll  = 0;

P_pitch = zeros(2); P_roll = zeros(2);
N = length(ax);
pitch_kal = zeros(N,1); roll_kal = zeros(N,1);

% Kalman filtering loop
for k = 1:N
    % --- PITCH ---
    % Prediction
    rate = gx(k);
    pitch = pitch + (rate - bias_pitch) * dt;

    P_pitch(1,1) = P_pitch(1,1) + dt * (dt*P_pitch(2,2) - P_pitch(1,2) - P_pitch(2,1) + Q_angle);
    P_pitch(1,2) = P_pitch(1,2) - dt * P_pitch(2,2);
    P_pitch(2,1) = P_pitch(2,1) - dt * P_pitch(2,2);
    P_pitch(2,2) = P_pitch(2,2) + Q_bias * dt;

    % Update
    S = P_pitch(1,1) + R_measure;
    K = [P_pitch(1,1)/S; P_pitch(2,1)/S];
    y = pitch_acc(k) - pitch;
    pitch = pitch + K(1) * y;
    bias_pitch = bias_pitch + K(2) * y;
    P_pitch = P_pitch - K * P_pitch(1,:);

    pitch_kal(k) = pitch;

    % --- ROLL ---
    rate = gy(k);
    roll = roll + (rate - bias_roll) * dt;

    P_roll(1,1) = P_roll(1,1) + dt * (dt*P_roll(2,2) - P_roll(1,2) - P_roll(2,1) + Q_angle);
    P_roll(1,2) = P_roll(1,2) - dt * P_roll(2,2);
    P_roll(2,1) = P_roll(2,1) - dt * P_roll(2,2);
    P_roll(2,2) = P_roll(2,2) + Q_bias * dt;

    S = P_roll(1,1) + R_measure;
    K = [P_roll(1,1)/S; P_roll(2,1)/S];
    y = roll_acc(k) - roll;
    roll = roll + K(1) * y;
    bias_roll = bias_roll + K(2) * y;
    P_roll = P_roll - K * P_roll(1,:);

    roll_kal(k) = roll;
end

% === Plot Results ===
figure;
subplot(2,1,1);
plot(pitch_acc, 'g--', 'DisplayName', 'Raw Pitch');
hold on;
plot(pitch_kal, 'r-', 'LineWidth', 1.2, 'DisplayName', 'Kalman Filtered Pitch');
title('Pitch: Raw vs Kalman Filtered');
xlabel('Sample'); ylabel('Pitch (°)');
legend; grid on;

subplot(2,1,2);
plot(roll_acc, 'g--', 'DisplayName', 'Raw Roll');
hold on;
plot(roll_kal, 'r-', 'LineWidth', 1.2, 'DisplayName', 'Kalman Filtered Roll');
title('Roll: Raw vs Kalman Filtered');
xlabel('Sample'); ylabel('Roll (°)');
legend; grid on;
