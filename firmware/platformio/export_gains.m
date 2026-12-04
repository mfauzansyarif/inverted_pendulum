% Tulis gain dan parameter ke firmware/arduino/arduino_pendulum/gains.h
% Jalankan setelah Source_Code_Utama.m dan Source_Code_Tambahan.m

fid = fopen(fullfile(fileparts(mfilename('fullpath')), '..', 'arduino', 'arduino_pendulum', 'gains.h'), 'w');
f4  = '%.8ef, %.8ef, %.8ef, %.8ef';

fprintf(fid, '#pragma once\n// Dibuat oleh export_gains.m (%s)\n', datestr(now));
fprintf(fid, '#define GAINS_VALID 1\n#define GAINS_TS %.6ff\n\n', Ts);

fprintf(fid, ['const float K_PP[4]  = {' f4 '};\n'], K_pp_discrete);
fprintf(fid, ['const float K_LQR[4] = {' f4 '};\n\n'], K_lqr_discrete);

fprintf(fid, ['const float AD[4][4] = {\n' repmat(['    {' f4 '},\n'], 1, 4) '};\n'], A_discrete');
fprintf(fid, ['const float BD[4] = {' f4 '};\n'], B_discrete);
fprintf(fid, ['const float LD[4][2] = {\n' repmat('    {%.8ef, %.8ef},\n', 1, 4) '};\n\n'], L_discrete');

fprintf(fid, 'const float P_M = %.8ef, P_L = %.8ef, P_G = %.6ff, P_J = %.8ef;\n', m, l, g, J);
fprintf(fid, 'const float P_MEFF = %.8ef, P_BEQ = %.8ef, P_C = %.8ef, P_ALPHA = %.8ef;\n\n', M_eff, b_eq, c, alpha);

fprintf(fid, 'const float SW_KE = %.6ff, SW_APUMP = %.6ff, SW_KX = %.6ff, SW_KV = %.6ff;\n', ...
    k_E_discrete, a_pump_discrete, k_x_discrete, k_v_discrete);
fprintf(fid, 'const float SW_AMAX = %.6ff, SW_TH_SW = %.8ef, SW_TH_HYS = %.8ef;\n', a_max, th_sw, th_hys);
fclose(fid);

fprintf('gains.h dibuat. Cek config.h: V_MAX = %.3f V, X_LIM = %.4f m\n', V_max, x_lim);
