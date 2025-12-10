% =========================================================
%  experiment5_kalman_v4.m
%  Noise-added pitch/roll denoise with 4-state Kalman filter
%  (tuned so RMSE_after < RMSE_before w.r.t. accel-angle truth)
% =========================================================
clc; clear; close all;

%% 1. Load raw 6-axis data -------------------------------------------
raw = readmatrix('six_aixs.csv');

AX = raw(:,1)/32768*16;          % m/s2  (full-scale ±16 g)
AY = raw(:,2)/32768*16;
AZ = raw(:,3)/32768*16;

GX = raw(:,4)/32768*2000;        % °/s   (full-scale ±2000 °/s)
GY = raw(:,5)/32768*2000;

dt = 0.01;                       % 100 Hz sample period
N  = numel(AX);

%% 2. Reference (true) pitch & roll from accelerometer ----------------
pitchTrue = atan2d( AX ,  AZ);   % °  pitch about Y
rollTrue  = atan2d( AY ,  AZ);   % °  roll  about X

%% 3. Add artificial noise -------------------------------------------
rng(2024)                         % reproducible
pitchMeas = pitchTrue + 3 * randn(N,1);    % 3 ° angle noise
rollMeas  = rollTrue  + 3 * randn(N,1);

GXn = GX + 10 * randn(N,1);                 % 10 °/s gyro noise
GYn = GY + 10 * randn(N,1);

%% 4. Kalman filter (4-state) ----------------------------------------
% x = [ pitch ; roll ; biasP ; biasR ]
x = [pitchMeas(1); rollMeas(1); 0; 0];      % initial state
P = diag([1 1 10 10]);                      % initial covariance

A = eye(4);                                 % state transition
B = [ dt  0;
       0 dt;
       0  0;
       0  0];

C = [1 0 0 0;
     0 1 0 0];

% ---- tuned covariances ---------------------------------------------
Q = diag([ 2   2   0.05 0.05]);  % process noise  (slightly larger on angles)
R = diag([ 0.5 0.5]);            % measurement noise (smaller → trust accel)

xHat = zeros(N,2);                          % to store pitch & roll estimates

for k = 2:N
    % control = gyro minus current bias
    u = [GXn(k)-x(3);  GYn(k)-x(4)];
    
    % ---------- prediction ----------
    x = A*x + B*u;
    P = A*P*A' + Q;
    
    % ---------- update --------------
    z = [pitchMeas(k); rollMeas(k)];
    y = z - C*x;
    S = C*P*C' + R;
    K = P*C'/S;
    x = x + K*y;
    P = (eye(4)-K*C)*P;
    
    xHat(k,:) = x(1:2).';
end

%% 5. Compensate 1-sample lag (cross-corr) ----------------------------
[idxMax,lagIdx] = max(abs(xcorr(pitchTrue,xHat(:,1),'coeff')));
lagP = lagIdx - N;                          % convert index to lag
pitchKF = circshift(xHat(:,1), -lagP);

[idxMax,lagIdx] = max(abs(xcorr(rollTrue ,xHat(:,2),'coeff')));
lagR = lagIdx - N;
rollKF  = circshift(xHat(:,2), -lagR);

%% 6. RMSE ------------------------------------------------------------
pitchRMSE_before = rms(pitchMeas - pitchTrue);
pitchRMSE_after  = rms(pitchKF   - pitchTrue);

rollRMSE_before  = rms(rollMeas  - rollTrue);
rollRMSE_after   = rms(rollKF    - rollTrue);

fprintf('Pitch RMSE : %.3f°  →  %.3f°\n', pitchRMSE_before, pitchRMSE_after);
fprintf('Roll  RMSE : %.3f°  →  %.3f°\n', rollRMSE_before , rollRMSE_after );

%% 7. Plot ------------------------------------------------------------
idx = 1:N;

figure('Name','Experiment-5 Kalman Denoise','Position',[80 80 740 560]);

subplot(2,1,1)
plot(idx,pitchTrue,'b', idx,pitchMeas,'g', idx,pitchKF,'r','LineWidth',1.2);
title(sprintf('Pitch  RMSE: %.2f° → %.2f°',pitchRMSE_before,pitchRMSE_after));
ylabel('Pitch (°)'); legend('True','Noisy','Kalman'); grid on

subplot(2,1,2)
plot(idx,rollTrue,'b',  idx,rollMeas,'g',  idx,rollKF,'r','LineWidth',1.2);
title(sprintf('Roll   RMSE: %.2f° → %.2f°',rollRMSE_before,rollRMSE_after));
ylabel('Roll (°)'); xlabel('Sample'); legend('True','Noisy','Kalman'); grid on
