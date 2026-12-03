function D = bacaLog(file)
% Baca log serial firmware menjadi tabel.
% Baris pesan '#' dan perintah yang diketik dibuang; jika ada beberapa sesi,
% yang diambil sesi terakhir (header t_ms terakhir).
txt = readlines(file);
txt = txt(contains(txt, ',') & ~startsWith(txt, '#'));
txt = txt(find(startsWith(txt, 't_ms'), 1, 'last'):end);

tmp = [tempname '.csv'];
writelines(txt, tmp);
D = readtable(tmp);
delete(tmp);

D.t = D.t_ms/1000;  % s
end
