% Identifikasi J (terhadap pivot) dan c dari ayun bebas
% Data: perintah f, cart dikunci, pendulum dilepas dari ~10 deg di posisi menggantung
clear; clc; close all;
addpath('..');

m = 0.175;  % kg, massa pendulum (batang seragam, tanpa beban ujung)
l = 0.16;   % m, setengah panjang batang = pivot ke pusat massa
g = 9.81;   % m/s^2
J_teori = 4/3*m*l^2;   % batang seragam terhadap ujung: m(2l)^2/3

files = {'ayun_run1.txt', 'ayun_run2.txt', 'ayun_run3.txt'};
n_pk  = 10;   % jumlah puncak yang dipakai

J = zeros(size(files));  c = J;  Td = J;
for i = 1:numel(files)
    D = bacaLog(files{i});
    phi = mod(D.theta, 2*pi) - pi;   % simpangan dari posisi menggantung (rad)

    % puncak positif setelah pendulum dilepas
    pk = find(islocalmax(phi, 'MinProminence', deg2rad(0.5)));
    pk = pk(phi(pk) < deg2rad(15));
    pk = pk(1:min(n_pk, end));
    A  = phi(pk);  tp = D.t(pk);

    Td(i) = mean(diff(tp));
    delta = log(A(1)/A(end))/(numel(A) - 1);        % logarithmic decrement
    zeta  = delta/sqrt(4*pi^2 + delta^2);
    wn    = 2*pi/Td(i)/sqrt(1 - zeta^2);
    J(i)  = m*g*l/wn^2;
    c(i)  = 2*zeta*wn*J(i);

    figure;
    subplot(2,1,1); plot(D.t, rad2deg(phi)); hold on; plot(tp, rad2deg(A), 'o'); grid on;
    xlabel('t (s)'); ylabel('\phi (deg)'); title(files{i}, 'Interpreter', 'none');
    % garis lurus di ln(A) = redaman viskos; melengkung = dominan gesekan Coulomb
    subplot(2,1,2); plot(0:numel(A)-1, log(A), 'o-'); grid on;
    xlabel('puncak ke-k'); ylabel('ln A');
end

fprintf('Td = %.4f +- %.4f s\n', mean(Td), std(Td));
fprintf('J  = %.4e +- %.1e kg m^2\n', mean(J), std(J));
fprintf('J teori = %.4e kg m^2 (selisih %.1f %%)\n', J_teori, 100*(mean(J) - J_teori)/J_teori);
fprintf('c  = %.4e +- %.1e N m s/rad\n', mean(c), std(c));
