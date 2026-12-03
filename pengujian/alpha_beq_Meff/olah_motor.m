% Identifikasi alpha, b_eq, M_eff dari uji step tegangan (perintah v <V>)
% Pendulum dilepas dari cart. Model: M_t*dv/dt + b_eq*v = alpha*(u - u_dz)
%   x(t) = vss*(t - tau*(1 - exp(-t/tau))),  tau = M_t/b_eq
clear; clc; close all;
addpath('..');

M  = 0.32;   % kg, massa cart
dm = 0.25;   % kg, beban tambahan

% file, u (V), pakai beban (0/1). Uji negatif boleh: tanda diabaikan.
uji = {
    'step_3V.txt',        3, 0
    'step_4V.txt',        4, 0
    'step_5V.txt',        5, 0
    'step_6V.txt',        6, 0
    'step_3V_beban.txt',  3, 1
    'step_4V_beban.txt',  4, 1
    'step_5V_beban.txt',  5, 1
    'step_6V_beban.txt',  6, 1
};

n = size(uji, 1);
u = abs([uji{:,2}]');  beban = logical([uji{:,3}]');
vss = zeros(n,1);  tau = vss;

figure; hold on; grid on;
for i = 1:n
    D  = bacaLog(uji{i,1});
    t  = D.t;
    x  = abs(D.x - D.x(1));
    xm = @(p, t) p(1)*(t - p(2)*(1 - exp(-t/p(2))));
    p  = fminsearch(@(p) sum((xm(p, t) - x).^2), [x(end)/t(end), 0.1]);
    vss(i) = p(1);  tau(i) = p(2);
    plot(t, x, '.', t, xm(p, t), 'k');
end
xlabel('t (s)'); ylabel('|x - x_0| (m)'); title('Fitting uji step');

tau0 = mean(tau(~beban));  tau1 = mean(tau(beban));
b_eq = dm/(tau1 - tau0);   % beda tau karena beban yang diketahui
M_t  = b_eq*tau0;

% vss = (alpha/b_eq)*(u - u_dz): kemiringan bebas dari deadband
k     = polyfit(u(~beban), vss(~beban), 1);
alpha = k(1)*b_eq;
u_dz  = -k(2)/k(1);

disp(table(u, beban, vss, tau));
fprintf('b_eq  = %.4f N s/m\n', b_eq);
fprintf('M_eff = %.4f kg  (inersia motor terpantul = %.4f kg)\n', M_t, M_t - M);
fprintf('alpha = %.4f N/V\n', alpha);
fprintf('u_dz dari perpotongan = %.3f V (bandingkan dengan uji ramp)\n', u_dz);

figure; plot(u(~beban), vss(~beban), 'o', u, polyval(k, u), 'k'); grid on;
xlabel('u (V)'); ylabel('v_{ss} (m/s)'); title('v_{ss} terhadap u');
