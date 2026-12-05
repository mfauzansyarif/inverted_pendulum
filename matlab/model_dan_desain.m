clear; clc; close all;

%% Declare Variabel
% syms dipakai supaya x1,x2,x3,x4, u boleh belum bernilai
syms x theta x_dot theta_dot u

% Sistem punya 4 state, yaitu X = [x1 x2 x3 x4]^T:
% 4 state tersebut adalah X = [x theta x_dot theta_dot]T
X = [x; theta; x_dot; theta_dot];

%% Inisialisasi Parameter
m = 0.175; % massa pendulum
l = 0.16; % panjang setengah pendulum
g = 9.8; % gravitasi
M = 0.32; % massa cart
I = (1/3)*m*(l^2); % inertia pendulum terhadap pusat massa
J = I + m*(l^2); % inertia pendulum terhadap pivot
N = 3.7; % gear ratio, belum diukur (masih dr jurnal)
r = 0.00635; % radius pulley, belum diukur (masih dr jurnal)
kt = 0.00767; % konstanta torsi motor, belum dicek datasheet (masih asumsi)
kb = 0.00767; % konstanta back-EMF motor, belum dicek datasheet (masih asumsi)
Ra = 2.6; % model resistansi armature, belum dicek datasheet (masih asumsi)
Jm = 3.9*(10^(-7)); % momen inertia rotor, belum dicek datasheet (masih asumsi)
Dm = 0; % koefisien redaman viscous, bernilai 0 karena 
        % nilai b yang sementara digunakan sudah mencakup Dm
b = 0.2; % koefisien gesekan rel, belum dicek datasheet (masih asumsi)
c = 4.5e-3; % koefisien gesekan pendulum terhadap pivot, data masih dari jurnal
V_max = 10; % batas saturasi tegangan, masih diambil dari jurnal
panjang_rel = 0.44;   % jarak antar sumbu pulley (estimasi dari belt 384-XL), belum diukur
x_lim       = 0.12;   % batas aman simpangan cart dari tengah (m), belum diukur

%% Parameter turunan
alpha = ((N*kt)/(Ra*r)); % pengubah tegangan menjadi gaya dorong
beta_e = (((N^2)*kt*kb)/(Ra*(r^2))); % koefisien back-EMF
M_eff = M + (((N^2)*Jm)/(r^2)); % massa efektif cart
b_eq = b + (((N^2)*Dm)/(r^2)) + beta_e; % koefisien gesekan/redaman efektif
alpha = 0.41;
b_eq = 8.3;
M_eff = 0.32;

%% Pemodelan Sistem Clone dari Plant (Nonlinear)
% Penyebut (determinan matriks inersia)
Delta = ((M_eff + m)*J) - (m^2*l^2*cos(theta)^2);

% Ruas kanan h = tau - C*qdot - Fv*qdot - G
h1 = alpha*u + m*l*theta_dot^2*sin(theta) - b_eq*x_dot;   % baris x
h2 = m*g*l*sin(theta) - c*theta_dot;                      % baris theta

% Percepatan: q_ddot = M^-1 * h
x_ddot     = ( J*h1 - m*l*cos(theta)*h2 ) / Delta;
theta_ddot = ( -m*l*cos(theta)*h1 + (M_eff + m)*h2 ) / Delta;

% Persamaan state nonlinear: Xdot = f(X,u)
f = [x_dot; theta_dot; x_ddot; theta_ddot];

% Persamaan output: y = [x; theta]
C = [1 0 0 0; 0 1 0 0];
D = [0; 0];

% Konversi ke fungsi numerik untuk simulasi (ode45 / Simulink)
f_nl = matlabFunction(f, 'Vars', {X, u}); % ini model nonlinear yang sudah
                                          % memiliki angka-angka sebagai
                                          % elemen

%% Pemodelan Sistem Hasil Linearisasi (Hasil Penurunan Manual)
% Linearisasi dilakukan di titik setimbang, yaitu ketika seluruh state
% bernilai 0 (X = 0) yang memiliki arti pendulum tegak ke atas dan seluruh
% kecepatan (baik translasi maupun rotasi) bernilai 0. Kemudian u = 0, yang
% artinya tidak ada gaya dorong (yang diconvert dari tegangan) pada cart

% Denominator di titik setimbang (Delta saat theta = 0)
q = ((M_eff + m)*J) - (m^2*l^2);

% Matriks A = df/dX dievaluasi pada (X_e, u_e)
fprintf('Matriks A Hasil Penurunan Manual:');
A = [0  0                      1              0;
     0  0                      0              1;
     0 -(m^2*g*l^2)/q         -(J*b_eq)/q     (m*l*c)/q;
     0  ((M_eff + m)*m*g*l)/q  (m*l*b_eq)/q  -((M_eff + m)*c)/q]

% Matriks B = df/du dievaluasi pada (X_e, u_e)
fprintf('Matriks B Hasil Penurunan Manual:');
B = [0; 0; (J*alpha)/q; -(m*l*alpha)/q]

% Matriks C dan D sudah didefinisikan di bagian nonlinear
% C = [1 0 0 0; 0 1 0 0];  D = [0; 0];

% Model state-space linear (LTI)
sys_lin = ss(A, B, C, D);

%% Verifikasi Penurunan Model Linear menggunakan Fungsi Matlab
% Turunkan A dan B langsung dari f nonlinear, lalu evaluasi di titik setimbang
X_e = [0; 0; 0; 0];
u_e = 0;

fprintf('Matriks A Hasil Penurunan Matlab:');
A_sym = double(subs(jacobian(f, X), [X; u], [X_e; u_e]))

fprintf('Matriks B Hasil Penurunan Matlab:');
B_sym = double(subs(jacobian(f, u), [X; u], [X_e; u_e]))

%% Analisis Model Linear
% Kestabilan open-loop: eigenvalue A
fprintf('Eigenvalue A (pole open-loop):\n');
eig_A = eig(A)

% Cek Controllability
Co = ctrb(A, B);
fprintf('Rank matriks controllability = %d (n = %d)\n', rank(Co), size(A,1));

% Cek Observability
Ob = obsv(A, C);
fprintf('Rank matriks observability   = %d (n = %d)\n', rank(Ob), size(A,1));

%% Simulasi Open-Loop: Nonlinear vs Linear
X_0     = [0; deg2rad(30); 0; 0];   % [x; theta = 5 sebagai simpangan awal; x_dot; theta_dot]
tspan  = [0 1];                    % pendulum cepat jatuh, 1 s cukup
u_ol   = 0;                        % open-loop: tanpa input

% Nonlinear
[t_nl, X_nl] = ode45(@(t,X) f_nl(X, u_ol), tspan, X_0);
% Linear
[t_li, X_li] = ode45(@(t,X) A*X + B*u_ol, tspan, X_0);

% Plot perbandingan
figure('Name','Open-loop: Nonlinear vs Linear');
subplot(2,1,1);
plot(t_nl, rad2deg(X_nl(:,2)), 'b', t_li, rad2deg(X_li(:,2)), 'r--', 'LineWidth',1.5);
ylabel('\theta (deg)'); legend('Nonlinear','Linear'); grid on;
title('Respons open-loop, \theta_0 = 5^\circ');
subplot(2,1,2);
plot(t_nl, X_nl(:,1), 'b', t_li, X_li(:,1), 'r--', 'LineWidth',1.5);
ylabel('x (m)'); xlabel('t (s)'); grid on;

fig_response_ol = gcf;        % ambil figure yang barusan dibuat
waitfor(fig_response_ol);

%% Simulasi dan Animasi 2D: Nonlinear vs Linear (dalam satu figure)
L_rod  = 2*l;
cart_w = 0.08; cart_h = 0.04;
t_anim = linspace(0, tspan(2), 150);
Xn = interp1(t_nl, X_nl, t_anim);   % nonlinear
Xl = interp1(t_li, X_li, t_anim);   % linear

figure('Name','Animasi: Nonlinear vs Linear','Position',[100 100 1000 400]);
judul = {'Nonlinear','Linear'};
Xall  = {Xn, Xl};
warna = {[0.3 0.6 0.9], [0.9 0.5 0.3]};

% Siapkan objek grafis sekali, lalu update posisinya (lebih cepat)
for i = 1:2
    ax(i) = subplot(1,2,i); hold on; axis equal; grid on;
    axis([-0.5 0.5 -0.4 0.4]);
    plot([-0.5 0.5], [-cart_h/2 -cart_h/2], 'k', 'LineWidth', 2);      % rel
    hCart(i) = rectangle('Position',[0 0 cart_w cart_h],'FaceColor',warna{i});
    hRod(i)  = plot([0 0],[0 L_rod],'r','LineWidth',3);
    hPiv(i)  = plot(0,0,'ko','MarkerFaceColor','k');
    hTtl(i)  = title(judul{i});
end

for k = 1:length(t_anim)
    for i = 1:2
        xc = Xall{i}(k,1); th = Xall{i}(k,2);
        set(hCart(i),'Position',[xc-cart_w/2, -cart_h/2, cart_w, cart_h]);
        set(hRod(i),'XData',[xc, xc+L_rod*sin(th)],'YData',[0, L_rod*cos(th)]);
        set(hPiv(i),'XData',xc,'YData',0);
        set(hTtl(i),'String',sprintf('%s | t = %.2f s, \\theta = %.1f^\\circ', ...
            judul{i}, t_anim(k), rad2deg(th)));
    end
    drawnow;
end

fig_response_cl = gcf;        % ambil figure yang barusan dibuat
waitfor(fig_response_cl);
%% Desain Kontroler 1: Pole Placement (Full-State Feedback)
% Spesifikasi: overshoot <= 5% (zeta = 0.7), settling time ~1.5 s
zeta = 0.7;
ts   = 1.5;
wn   = 4/(zeta*ts);

% Pole dominan + pole cepat (3-5x lebih cepat)
p_dom  = [-zeta*wn + 1j*wn*sqrt(1-zeta^2), -zeta*wn - 1j*wn*sqrt(1-zeta^2)];
p_fast = [-10, -12];
p_des  = [p_dom, p_fast];

K_pp = place(A, B, p_des)              % gain state feedback, u = -K*X

% Verifikasi pole closed-loop (analitik)
eig_cl_pp = eig(A - B*K_pp)

%% Desain Observer (Luenberger, Pole Placement)
% Hanya x dan theta yang terukur (y = C*X), sehingga x_dot dan theta_dot
% diestimasi oleh observer:
%   X_hat_dot = A*X_hat + B*u + L*(y - C*X_hat)

% Pole observer: 3-5x lebih cepat dari pole kontroler tercepat (-12),
% tapi tidak terlalu cepat agar tidak sensitif noise & tetap aman untuk Ts
p_obs = [-30, -32, -34, -36];

L = place(A', C', p_obs)'           % gain observer (4x2)

% Verifikasi pole observer (analitik)
eig_obs = eig(A - L*C)

%% Desain Kontroler LQR (Full-State Feedback)
% Bobot dengan aturan Bryson: 1/(nilai maksimum yang diizinkan)^2
x_max         = 0.10;          % simpangan cart maksimum (m)
theta_max     = deg2rad(5);    % simpangan pendulum maksimum (rad)
x_dot_max     = 0.5;           % kecepatan cart maksimum (m/s)
theta_dot_max = 1.0;           % kecepatan sudut pendulum maksimum (rad/s)

Q = diag([1/x_max^2, 1/theta_max^2, 1/x_dot_max^2, 1/theta_dot_max^2]);
R = 1/V_max^2;                 % penalti tegangan (batas saturasi)

K_lqr = lqr(A, B, Q, R)        % gain state feedback, u = -K_lqr*X

% Verifikasi pole closed-loop (analitik)
eig_cl_lqr = eig(A - B*K_lqr)

%% Desain Diskrit (untuk Firmware)
% Waktu sampling sama dengan loop kontrol di firmware
Ts = 0.005;

% Diskritisasi model linear dengan zero-order hold
sys_discrete = c2d(sys_lin, Ts, 'zoh');
[A_discrete, B_discrete] = ssdata(sys_discrete);

% Pole kontinu dipetakan ke bidang z: z = exp(p*Ts)
z_pp  = exp(p_des*Ts);      % pole kontroler pole placement
z_obs = exp(p_obs*Ts);      % pole observer

% Gain state feedback diskrit, u(k) = -K*X(k)
fprintf('Gain Pole Placement Diskrit:');
K_pp_discrete = place(A_discrete, B_discrete, z_pp)

fprintf('Gain LQR Diskrit (Q dan R sama dengan versi kontinu):');
K_lqr_discrete = dlqr(A_discrete, B_discrete, Q, R)

% Gain observer diskrit, bentuk firmware:
%   X_hat(k+1) = Ad*X_hat(k) + Bd*u(k) + Ld*(y(k) - C*X_hat(k))
% sehingga dinamika error = (Ad - Ld*C)
fprintf('Gain Observer Diskrit:');
L_discrete = place(A_discrete', C', z_obs)'

%% Cek Kestabilan Diskrit
% Sistem diskrit stabil jika semua |eigenvalue| < 1 (di dalam lingkaran satuan)
mag_pp  = abs(eig(A_discrete - B_discrete*K_pp_discrete));
mag_lqr = abs(eig(A_discrete - B_discrete*K_lqr_discrete));
mag_obs = abs(eig(A_discrete - L_discrete*C));

fprintf('|eig| Pole Placement : %s -> stabil = %d\n', mat2str(mag_pp',  4), all(mag_pp  < 1));
fprintf('|eig| LQR            : %s -> stabil = %d\n', mat2str(mag_lqr', 4), all(mag_lqr < 1));
fprintf('|eig| Observer       : %s -> stabil = %d\n', mat2str(mag_obs', 4), all(mag_obs < 1));

%% Parameter Swing-Up (Placeholder)
% Nilai sementara, belum dituning. Ikut diekspor ke gains.h oleh export_gains.m
k_E_discrete    = 100;            % gain energy pumping
a_pump_discrete = 3;              % akselerasi pumping
k_x_discrete    = 10;             % gain koreksi posisi cart
k_v_discrete    = 5;              % gain koreksi kecepatan cart
a_max           = 6;              % batas akselerasi cart
th_sw           = deg2rad(20);    % sudut switching swing-up -> balancing
th_hys          = deg2rad(10);    % histeresis switching


%% Simulasi Closed-Loop (Plant Nonlinear)
% Skema 1: Pole placement (state feedback)        u = -K_pp*X
% Skema 2: Pole placement + observer              u = -K_pp*X_hat
% Skema 3: LQR (state feedback, pembanding)       u = -K_lqr*X

t_end  = 4;                       % durasi simulasi (s)
t_dist = 2;                       % waktu disturbance (s)
dist   = deg2rad(60);             % dorongan: tambahan kecepatan sudut 80 deg/s

X0    = [0; deg2rad(5); 0; 0];    % kondisi awal plant
Xhat0 = [X0(1); X0(2); 0; 0];     % observer: posisi dari sensor, kecepatan tidak diketahui

nama = {'Pole Placement','Pole Placement + Observer','LQR'};
T = cell(1,3); Z = cell(1,3); U = cell(1,3);

opts  = odeset('Events', @(t,Zs) railLimit(t, Zs, x_lim));   % logic batas rel
crash = false(1,3);                                          % penanda skema yang menabrak

for s = 1:3
    dyn = @(t,Zs) cl_dyn(Zs, s, f_nl, A, B, C, K_pp, K_lqr, L, V_max);

    % Segmen 1: 0 -> t_dist
    [t1, Z1, te1] = ode45(dyn, [0 t_dist], [X0; Xhat0], opts);
    if ~isempty(te1)                              % menabrak sebelum disturbance
        crash(s) = true;  t2 = [];  Z2 = zeros(0,8);
    else
        % Disturbance: pendulum didorong (observer tidak tahu)
        Zd = Z1(end,:)';  Zd(4) = Zd(4) + dist;
        % Segmen 2: t_dist -> t_end
        [t2, Z2, te2] = ode45(dyn, [t_dist t_end], Zd, opts);
        crash(s) = ~isempty(te2);
        t2 = t2(2:end);  Z2 = Z2(2:end,:);
    end

    T{s} = [t1; t2];
    Z{s} = [Z1; Z2];
    U{s} = arrayfun(@(k) ctrl_u(Z{s}(k,:)', s, K_pp, K_lqr, V_max), 1:length(T{s}))';

    if crash(s)
        fprintf('%s: cart menabrak batas rel pada t = %.2f s\n', nama{s}, T{s}(end));
    end
end

%% Plot hasil
figure('Name','Closed-loop: perbandingan 3 skema');
gaya = {'b','r--','k-.'};

subplot(3,1,1); hold on; grid on;
for s = 1:3, plot(T{s}, rad2deg(Z{s}(:,2)), gaya{s}, 'LineWidth',1.5); end
ylabel('\theta (deg)'); legend(nama); title('Respons closed-loop (plant nonlinear)');
xline(t_dist,':','Disturbance');

subplot(3,1,2); hold on; grid on;
for s = 1:3, plot(T{s}, Z{s}(:,1), gaya{s}, 'LineWidth',1.5); end
ylabel('x (m)');
yline([x_lim -x_lim],'m:','Batas rel');
xline(t_dist,':');

subplot(3,1,3); hold on; grid on;
for s = 1:3, plot(T{s}, U{s}, gaya{s}, 'LineWidth',1.5); end
yline([V_max -V_max],'m:','Saturasi');
ylabel('u = e_a (V)'); xlabel('t (s)');

fig_response_cl = gcf;        % ambil figure yang barusan dibuat
waitfor(fig_response_cl);

%% Animasi 2D Closed-Loop: 3 Skema (Real-Time)
L_rod  = 2*l;
cart_w = 0.08; cart_h = 0.04;
fps    = 30;                                   % frame per detik
t_anim = 0:1/fps:t_end;                        % waktu animasi = waktu simulasi
warna  = {[0.3 0.6 0.9], [0.9 0.5 0.3], [0.4 0.7 0.4]};
Xa = cell(1,3); Ua = cell(1,3);

fig_cl = figure('Name','Animasi Closed-Loop','Position',[50 100 1400 400]);
for s = 1:3
    % 'previous','extrap': jika menabrak, cart diam di posisi terakhir
    Xa{s} = interp1(T{s}, Z{s}(:,1:2), t_anim, 'previous', 'extrap');
    Ua{s} = interp1(T{s}, U{s},        t_anim, 'previous', 'extrap');

    subplot(1,3,s); hold on; axis equal; grid on;
    axis([-0.3 0.3 -0.1 0.4]);
    plot([-panjang_rel/2 panjang_rel/2], [-cart_h/2 -cart_h/2], 'k', 'LineWidth', 2);  % rel
    xline([-x_lim x_lim], 'm:');                                                   % batas aman
    hCart(s) = rectangle('Position',[0 0 cart_w cart_h],'FaceColor',warna{s});
    hRod(s)  = plot([0 0],[0 L_rod],'r','LineWidth',3);
    hPiv(s)  = plot(0,0,'ko','MarkerFaceColor','k');
    hTtl(s)  = title(nama{s});
end

tic;                                           % mulai jam real-time
for k = 1:length(t_anim)
    if ~isvalid(fig_cl), break; end
    for s = 1:3
        xc = Xa{s}(k,1); th = Xa{s}(k,2);
        set(hCart(s),'Position',[xc-cart_w/2, -cart_h/2, cart_w, cart_h]);
        set(hRod(s),'XData',[xc, xc+L_rod*sin(th)],'YData',[0, L_rod*cos(th)]);
        set(hPiv(s),'XData',xc,'YData',0);

        % Status: CRASH / DORONGAN / normal
        if crash(s) && t_anim(k) >= T{s}(end)
            info = '  << CRASH (batas rel)';
            set(hCart(s),'FaceColor',[0.9 0.2 0.2]);          % cart jadi merah
        elseif t_anim(k) >= t_dist && t_anim(k) < t_dist + 0.3
            info = '  << DORONGAN';
        else
            info = '';
        end

        set(hTtl(s),'String',sprintf('%s\nt = %.2f s, \\theta = %.1f^\\circ, u = %.1f V%s', ...
            nama{s}, t_anim(k), rad2deg(th), Ua{s}(k), info));
    end
    drawnow;

    % Sinkronisasi real-time: tunggu sampai waktu nyata = waktu simulasi
    sisa = t_anim(k) - toc;
    if sisa > 0, pause(sisa); end
end
fprintf('Durasi animasi: %.2f s (waktu simulasi: %.2f s)\n', toc, t_end);

%% Simulasi Swing-Up + Balancing (Plant Nonlinear, Loop Diskrit seperti Firmware)
% Hukum kendali sama persis dengan swingupU() di firmware:
%   1. E    = 1/2*J*theta_dot^2 + m*g*l*(cos(theta) - 1)   (E = 0 tegak, -2mgl menggantung)
%   2. a    = sat(k_E*E*theta_dot*cos(theta), +-a_pump)
%   3. xdd  = sat(a - k_x*x - k_v*x_dot, +-a_max)
%   4. u    = (Mx*xdd + Nx)/alpha, saturasi +-V_max  (partial feedback linearization)
%   5. |theta| < th_sw -> balancing (u = -K*X), |theta| > th_sw + th_hys -> swing-up lagi
% Tip tuning: setelah script dijalankan sekali, ubah nilai di section
% "Parameter Swing-Up" lalu jalankan section itu dan section ini saja (Ctrl+Enter)

t_end_sw  = 12;                        % durasi simulasi (s)
N_sw      = round(t_end_sw/Ts);        % jumlah langkah diskrit
K_balance = K_lqr_discrete;            % samakan dengan gain balancing yang dipakai firmware
X0_sw     = [0; pi - deg2rad(5); 0; 0];% menggantung + simpangan kecil agar pompa bisa mulai

% Parameter untuk fungsi swingup_u
par_sw = struct('m', m, 'l', l, 'g', g, 'J', J, 'c', c, 'M_eff', M_eff, ...
                'b_eq', b_eq, 'alpha', alpha, 'V_max', V_max, ...
                'k_E', k_E_discrete, 'a_pump', a_pump_discrete, ...
                'k_x', k_x_discrete, 'k_v', k_v_discrete, 'a_max', a_max);

t_sw    = (0:N_sw)'*Ts;
X_sw    = zeros(N_sw+1, 4);  X_sw(1,:) = X0_sw';
U_sw    = zeros(N_sw, 1);
E_sw    = zeros(N_sw, 1);
mode_sw = zeros(N_sw, 1);              % 0 = swing-up, 1 = balancing

mode_now      = 0;
t_catch   = NaN;                       % waktu pertama kali masuk balancing
crash_sw  = false;
opts_sw   = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);

for k = 1:N_sw
    Xk = X_sw(k,:)';
    th = atan2(sin(Xk(2)), cos(Xk(2)));          % wrap theta ke [-pi, pi]

    % Aturan switching dengan histeresis
    if mode_now == 0 && abs(th) < th_sw
        mode_now = 1;
        if isnan(t_catch), t_catch = t_sw(k); end
    elseif mode_now == 1 && abs(th) > th_sw + th_hys
        mode_now = 0;
    end

    % Hitung u (ditahan konstan selama satu periode sampling, seperti firmware)
    [u_su, E_sw(k)] = swingup_u(Xk, par_sw);
    if mode_now == 1
        u = -K_balance*[Xk(1); th; Xk(3); Xk(4)];
        u = max(min(u, V_max), -V_max);
    else
        u = u_su;
    end
    U_sw(k)    = u;
    mode_sw(k) = mode_now;

    % Integrasi plant nonlinear selama Ts dengan u tetap (zero-order hold)
    [~, X_step]  = ode45(@(t,X) f_nl(X, u), [0 Ts], Xk, opts_sw);
    X_sw(k+1,:)  = X_step(end,:);

    % Cek batas rel
    if abs(X_sw(k+1,1)) > x_lim
        crash_sw = true;
        X_sw = X_sw(1:k+1,:);  t_sw = t_sw(1:k+1);
        U_sw = U_sw(1:k);      E_sw = E_sw(1:k);  mode_sw = mode_sw(1:k);
        break;
    end
end

theta_deg_sw = rad2deg(atan2(sin(X_sw(:,2)), cos(X_sw(:,2))));

% Ringkasan hasil
fprintf('========== Hasil Swing-Up ==========\n');
fprintf('k_E = %g, a_pump = %g, k_x = %g, k_v = %g, a_max = %g\n', ...
        k_E_discrete, a_pump_discrete, k_x_discrete, k_v_discrete, a_max);
if crash_sw
    fprintf('GAGAL: cart menabrak batas rel pada t = %.2f s\n', t_sw(end));
elseif isnan(t_catch)
    fprintf('GAGAL: pendulum tidak pernah masuk +-%.0f deg (E maksimum = %.3f J, target 0)\n', ...
            rad2deg(th_sw), max(E_sw));
else
    idx_last = t_sw >= t_sw(end) - 1;          % 1 detik terakhir
    tegak    = all(abs(theta_deg_sw(idx_last)) < 5);
    fprintf('Masuk balancing pertama kali pada t = %.2f s\n', t_catch);
    fprintf('Tetap tegak di 1 s terakhir (|theta| < 5 deg) = %d\n', tegak);
end
fprintf('max|x| = %.3f m (batas %.2f m), jumlah switching = %d\n', ...
        max(abs(X_sw(:,1))), x_lim, sum(abs(diff(mode_sw))));
fprintf('Persentase waktu u saturasi = %.0f%%\n', 100*mean(abs(U_sw) >= V_max - 1e-6));

% Plot
figure('Name','Swing-Up + Balancing');
subplot(4,1,1); hold on; grid on;
plot(t_sw, theta_deg_sw, 'b', 'LineWidth', 1.4);
yline([rad2deg(th_sw) -rad2deg(th_sw)], 'g:', 'Switching');
if ~isnan(t_catch), xline(t_catch, 'k:', 'Balancing'); end
ylabel('\theta (deg)'); legend('\theta(t)', 'Location', 'best');
title('Swing-up + balancing (plant nonlinear, Ts = 5 ms)');

subplot(4,1,2); hold on; grid on;
plot(t_sw, X_sw(:,1), 'b', 'LineWidth', 1.4);
yline([x_lim -x_lim], 'm:', 'Batas rel');
ylabel('x (m)'); legend('x(t)', 'Location', 'best');

subplot(4,1,3); hold on; grid on;
stairs(t_sw(1:end-1), U_sw, 'b', 'LineWidth', 1.2);
yline([V_max -V_max], 'm:', 'Saturasi');
ylabel('u = e_a (V)'); legend('u(t)', 'Location', 'best');

subplot(4,1,4); hold on; grid on;
plot(t_sw(1:end-1), E_sw, 'b', 'LineWidth', 1.4);
yline(0, 'g:', 'Target (tegak)');
yline(-2*m*g*l, 'k:', 'Menggantung');
ylabel('E (J)'); xlabel('t (s)'); legend('E(t)', 'Location', 'best');

fig_response_sw = gcf;        % ambil figure yang barusan dibuat
waitfor(fig_response_sw);

%% Animasi 2D Swing-Up + Balancing (Real-Time)
L_rod  = 2*l;
cart_w = 0.08; cart_h = 0.04;
fps    = 30;                                   % frame per detik
t_anim = 0:1/fps:t_sw(end);                    % waktu animasi = waktu simulasi

% 'previous','extrap': jika menabrak, cart diam di posisi terakhir
Xa_sw    = interp1(t_sw,          X_sw(:,1:2), t_anim, 'previous', 'extrap');
Ua_sw    = interp1(t_sw(1:end-1), U_sw,        t_anim, 'previous', 'extrap');
Ea_sw    = interp1(t_sw(1:end-1), E_sw,        t_anim, 'previous', 'extrap');
modea_sw = interp1(t_sw(1:end-1), mode_sw,     t_anim, 'previous', 'extrap');

fig_sw = figure('Name','Animasi Swing-Up + Balancing','Position',[100 100 700 600]);
hold on; axis equal; grid on;
axis([-0.3 0.3 -0.4 0.4]);
plot([-panjang_rel/2 panjang_rel/2], [-cart_h/2 -cart_h/2], 'k', 'LineWidth', 2);  % rel
xline([-x_lim x_lim], 'm:');                                                   % batas aman
hCart_sw = rectangle('Position',[0 0 cart_w cart_h],'FaceColor',[0.3 0.6 0.9]);
hRod_sw  = plot([0 0],[0 -L_rod],'r','LineWidth',3);
hPiv_sw  = plot(0,0,'ko','MarkerFaceColor','k');
hTtl_sw  = title('Swing-Up + Balancing');

tic;                                           % mulai jam real-time
for k = 1:length(t_anim)
    if ~isvalid(fig_sw), break; end
    xc = Xa_sw(k,1); th = Xa_sw(k,2);
    set(hCart_sw,'Position',[xc-cart_w/2, -cart_h/2, cart_w, cart_h]);
    set(hRod_sw,'XData',[xc, xc+L_rod*sin(th)],'YData',[0, L_rod*cos(th)]);
    set(hPiv_sw,'XData',xc,'YData',0);

    % Status: CRASH / BALANCING / SWING-UP
    if crash_sw && t_anim(k) >= t_sw(end)
        info = 'CRASH (batas rel)';
        set(hCart_sw,'FaceColor',[0.9 0.2 0.2]);           % cart jadi merah
    elseif modea_sw(k) == 1
        info = 'BALANCING';
        set(hCart_sw,'FaceColor',[0.4 0.7 0.4]);           % cart jadi hijau
    else
        info = 'SWING-UP';
        set(hCart_sw,'FaceColor',[0.3 0.6 0.9]);
    end

    th_deg = rad2deg(atan2(sin(th), cos(th)));      % tampilkan theta di [-180, 180]
    set(hTtl_sw,'String',sprintf('%s\nt = %.2f s, \\theta = %.1f^\\circ, u = %.1f V, E = %.3f J', ...
        info, t_anim(k), th_deg, Ua_sw(k), Ea_sw(k)));
    drawnow;

    % Sinkronisasi real-time: tunggu sampai waktu nyata = waktu simulasi
    sisa = t_anim(k) - toc;
    if sisa > 0, pause(sisa); end
end
fprintf('Durasi animasi swing-up: %.2f s (waktu simulasi: %.2f s)\n', toc, t_sw(end));

%% Fungsi lokal
function dZ = cl_dyn(Z, s, f_nl, A, B, C, K_pp, K_lqr, L, V_max)
    X  = Z(1:4);                 % state plant (nonlinear)
    Xh = Z(5:8);                 % state estimasi observer
    u  = ctrl_u(Z, s, K_pp, K_lqr, V_max);
    dX  = f_nl(X, u);                          % plant nonlinear
    y   = C*X;                                  % pengukuran encoder
    dXh = A*Xh + B*u + L*(y - C*Xh);            % observer Luenberger
    dZ  = [dX; dXh];
end

function u = ctrl_u(Z, s, K_pp, K_lqr, V_max)
    X = Z(1:4); Xh = Z(5:8);
    switch s
        case 1, u = -K_pp*X;     % pole placement
        case 2, u = -K_pp*Xh;    % pole placement + observer
        case 3, u = -K_lqr*X;    % LQR
    end
    u = max(min(u, V_max), -V_max);   % saturasi tegangan
end

function [value, isterminal, direction] = railLimit(~, Z, x_lim)
    value      = x_lim - abs(Z(1));   % = 0 saat cart menyentuh batas
    isterminal = 1;                   % hentikan simulasi
    direction  = -1;
end

function [u, E] = swingup_u(X, p)
    % Hukum swing-up, sama persis dengan swingupU() di firmware
    x = X(1); th = X(2); x_dot = X(3); th_dot = X(4);

    % 1. Energi pendulum (E = 0 saat tegak)
    E = 0.5*p.J*th_dot^2 + p.m*p.g*p.l*(cos(th) - 1);

    % 2. Percepatan pompa energi
    a = p.k_E*E*th_dot*cos(th);
    a = max(min(a, p.a_pump), -p.a_pump);

    % 3. Penahan cart agar tetap di tengah
    xdd_des = a - p.k_x*x - p.k_v*x_dot;
    xdd_des = max(min(xdd_des, p.a_max), -p.a_max);

    % 4. Konversi percepatan ke tegangan (partial feedback linearization)
    mlc = p.m*p.l*cos(th);
    Mx  = p.M_eff + p.m - mlc^2/p.J;
    Nx  = (mlc/p.J)*(p.m*p.g*p.l*sin(th) - p.c*th_dot) ...
          - p.m*p.l*sin(th)*th_dot^2 + p.b_eq*x_dot;
    u   = (Mx*xdd_des + Nx)/p.alpha;
    u   = max(min(u, p.V_max), -p.V_max);
end
