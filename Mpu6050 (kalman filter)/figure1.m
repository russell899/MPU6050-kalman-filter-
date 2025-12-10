
% Script 1: Raw pitch and roll estimation from accelerometer (no Kalman filter)
data = readmatrix('six_aixs.csv');
ax = data(:,1); ay = data(:,2); az = data(:,3);

pitch_acc = atan2(ay, sqrt(ax.^2 + az.^2)) * 180 / pi;
roll_acc = atan2(-ax, az) * 180 / pi;

figure;
subplot(2,1,1);
plot(pitch_acc, 'g--'); grid on;
title('Pitch from Accelerometer');
xlabel('Sample'); ylabel('Pitch (°)');

subplot(2,1,2);
plot(roll_acc, 'g--'); grid on;
title('Roll from Accelerometer');
xlabel('Sample'); ylabel('Roll (°)');
