
% Script 2: Kalman-filtered pitch and roll estimation
data = readmatrix('six_aixs.csv');
ax = data(:,1); ay = data(:,2); az = data(:,3);
gx = data(:,4); gy = data(:,5);

dt = 0.01;
Q_angle = 0.001; Q_bias = 0.003; R_measure = 0.03;

% Initial conditions
pitch = atan2(ay(1), sqrt(ax(1)^2 + az(1)^2)) * 180 / pi;
roll = atan2(-ax(1), az(1)) * 180 / pi;
bias_pitch = 0; bias_roll = 0;
P_pitch = zeros(2,2); P_roll = zeros(2,2);

N = length(ax);
pitch_kal = zeros(N,1); roll_kal = zeros(N,1);

for k = 1:N
    pitch_acc = atan2(ay(k), sqrt(ax(k)^2 + az(k)^2)) * 180 / pi;
    roll_acc  = atan2(-ax(k), az(k)) * 180 / pi;

    % ----- Pitch Kalman -----
    rate_pitch = gx(k);
    pitch = pitch + (rate_pitch - bias_pitch) * dt;

    P_pitch(1,1) = P_pitch(1,1) + dt * (dt*P_pitch(2,2) - P_pitch(1,2) - P_pitch(2,1) + Q_angle);
    P_pitch(1,2) = P_pitch(1,2) - dt * P_pitch(2,2);
    P_pitch(2,1) = P_pitch(2,1) - dt * P_pitch(2,2);
    P_pitch(2,2) = P_pitch(2,2) + Q_bias * dt;

    S = P_pitch(1,1) + R_measure;
    K = [P_pitch(1,1)/S; P_pitch(2,1)/S];

    y = pitch_acc - pitch;
    pitch = pitch + K(1) * y;
    bias_pitch = bias_pitch + K(2) * y;

    P_pitch = P_pitch - K * P_pitch(1,:);

    % ----- Roll Kalman -----
    rate_roll = gy(k);
    roll = roll + (rate_roll - bias_roll) * dt;

    P_roll(1,1) = P_roll(1,1) + dt * (dt*P_roll(2,2) - P_roll(1,2) - P_roll(2,1) + Q_angle);
    P_roll(1,2) = P_roll(1,2) - dt * P_roll(2,2);
    P_roll(2,1) = P_roll(2,1) - dt * P_roll(2,2);
    P_roll(2,2) = P_roll(2,2) + Q_bias * dt;

    S = P_roll(1,1) + R_measure;
    K = [P_roll(1,1)/S; P_roll(2,1)/S];

    y = roll_acc - roll;
    roll = roll + K(1) * y;
    bias_roll = bias_roll + K(2) * y;

    P_roll = P_roll - K * P_roll(1,:);

    pitch_kal(k) = pitch;
    roll_kal(k) = roll;
end

% Plot results
figure;
subplot(2,1,1);
plot(pitch_kal, 'r'); grid on;
title('Pitch - Kalman Filtered');
xlabel('Sample'); ylabel('Pitch (°)');

subplot(2,1,2);
plot(roll_kal, 'r'); grid on;
title('Roll - Kalman Filtered');
xlabel('Sample'); ylabel('Roll (°)');
