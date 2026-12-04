% Deadband motor dari uji ramp (perintah r dan r-)
% Firmware sudah mencetak "# cart bergerak pada u = ...". Skrip ini merata-ratakan
% beberapa run dan menampilkan kurvanya.
clear; clc; close all;
addpath('..');

Q_X = 4.315e-5;   % m/count, sama dengan config.h
files_pos = {'ramp_pos1.txt', 'ramp_pos2.txt', 'ramp_pos3.txt'};
files_neg = {'ramp_neg1.txt', 'ramp_neg2.txt', 'ramp_neg3.txt'};

files = [files_pos, files_neg];
u_dz  = zeros(size(files));
figure; hold on; grid on;
for i = 1:numel(files)
    D = bacaLog(files{i});
    dx = abs(D.x - D.x(1));
    u_dz(i) = abs(D.u_sat(find(dx > 5*Q_X, 1)));   % ambang sama dengan firmware
    plot(D.u_sat, dx*1e3);
end
xlabel('u (V)'); ylabel('|x - x_0| (mm)'); title('Uji ramp');

np = numel(files_pos);
fprintf('U_DZ_POS = %.3f +- %.3f V\n', mean(u_dz(1:np)), std(u_dz(1:np)));
fprintf('U_DZ_NEG = %.3f +- %.3f V\n', mean(u_dz(np+1:end)), std(u_dz(np+1:end)));
