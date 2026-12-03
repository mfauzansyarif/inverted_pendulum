% Kalibrasi Q_X dan CPR_TH_X4 (perintah f, cart/pendulum digerakkan tangan)
% Log memakai nilai config.h saat ini; skala dikoreksi dari jarak/putaran sebenarnya.
clear; clc; close all;
addpath('..');

Q_X_lama   = 2.5e-5;   % m/count, config.h saat log diambil
CPR_lama   = 9600;     % count/putaran (x4), config.h saat log diambil
dx_real    = 0.20;     % m, jarak geser cart diukur penggaris
n_putaran  = 10;       % putaran penuh pendulum

D = bacaLog('geser_cart.txt');
dx_log = abs(D.x(end) - D.x(1));
Q_X = Q_X_lama*dx_real/dx_log;

D = bacaLog('putar_pendulum.txt');
th = unwrap(D.theta);               % theta di log ter-wrap ke [-pi, pi)
dth_log = abs(th(end) - th(1));
CPR = round(CPR_lama*dth_log/(2*pi*n_putaran));

fprintf('Q_X       = %.4e m/count\n', Q_X);
fprintf('CPR_TH_X4 = %d count/putaran\n', CPR);
