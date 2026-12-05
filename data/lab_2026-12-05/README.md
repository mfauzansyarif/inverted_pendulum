# Lab 5 Des 2026 – closed-loop, gangguan, swing-up

Semua log: CSV `t_ms,skema,mode,x,theta,xdot,thetadot,xh1,xh2,xh3,xh4,u_cmd,u_sat` (Ts 5 ms, 921600 baud, PuTTY). Baris `#` = pesan firmware / catatan.

## Catatan sesi
- Tegangan motor terukur (k 1, v 10, cart ditahan): **11.16 V** (asumsi model 10 V).
- `SIGN_U` dibalik ke +1 (log run pertama: u+ → x turun). SIGN_X −1, SIGN_TH +1 tetap.
- Stopper fisik dari titik `z` di tengah: x = −0.1205 m / +0.1162 m (rel bebas ±~11.8 cm).
- Semua T2/T3 pakai `k 1`, gain diskrit hasil export 4 Des.

## T2 – stabilisasi (1 run per skema, ada dorongan kecil)
| File | Skema | Catatan |
|---|---|---|
| T2_PP_k1_run1.txt | 1 PP | dorong ~15 s; limit cycle cart ±6–7 cm |
| T2_PPObs_k1_run1.txt | 2 PP+obs | dorong ~16 s; paling halus |
| T2_LQR_k1_run1.txt | 3 LQR | dorong ~15 s; θ paling kecil, u paling besar |

## T3 – gangguan ketuk pendulum (3 run per skema, video ada)
T3_PP_run1..3, T3_PPObs_run1..3, T3_LQR_run1..3. Semua run tidak jatuh.

## T4 – swing-up
| File | Setting | Hasil |
|---|---|---|
| T4_s3_placeholder_try1.txt | gain awal, X_LIM 0.12 | hampir, STOP batas rel |
| T4_s3_placeholder_try2_berhasil.txt | gain awal, X_LIM 0.135 (z meleset 1.5 cm) | **berhasil** 2x naik |
| T4_s1_placeholder_try1_gagal.txt | s1, gain awal | gagal tangkap (cart di stopper) |
| T4_s3_softlimit_gagal_runs.txt | X_SOFT 0.09, X_LIM 0.11 | gagal, energi berlebih |
| T4_s3_KE50_gagal_runs.txt | KE 50, APUMP 2, KX 15 | gagal |
| T4_s3_TH12_gagal_runs.txt | + KV 10, TH_SW 12° (bug soft limit) | gagal, pendulum berputar |
| T4_s3_final_9run.txt | setting tuning + bug diperbaiki | 3/9 berhasil |
| T4_awal_s2_s1_3run_berhasil.txt | gain awal, z di tengah, soft limit off | 3/3 berhasil (run C = swing-up sejati dari ~2°) |

Gain swing-up awal: SW_KE 100, SW_APUMP 3, SW_KX 10, SW_KV 5, SW_AMAX 6, TH_SW 20°, TH_HYS 10°.

## T1c – open-loop + gangguan (motor mati, perintah `f`, video ada)
| File | θ awal | Jatuh ke arah | 5°→90° |
|---|---|---|---|
| T1c_jatuh_run1.txt | −0.8° | + | 0.44 s |
| T1c_jatuh_run2.txt | −3.1° | − | 0.39 s |
| T1c_jatuh_run3.txt | −3.1° | − | 0.44 s |

Cart praktis diam (gerak < 1 mm), u = 0. Teori linear pivot tetap: λ = √(mgl/J) ≈ 6.8 1/s → ln(90/5)/λ ≈ 0.43 s, cocok.

### T1c_bawah_tap.txt – ayunan bebas di posisi bawah (motor mati)
- Amplitudo awal 34°, 19 puncak sampai ~2.4°, periode rata-rata 0.918 s → ω ≈ 6.84 rad/s (model √(mgl/J) = 6.78, selisih ~1%).
- Peluruhan hampir linear (turun ~2°/siklus) → ada gesekan Coulomb di pivot, bukan cuma viskos.
- Fit A(n+1) = 0.9715·A(n) − 1.25°: c_viskos ≈ 3.7e-4 N·m·s/rad + torsi Coulomb ≈ 1.5e-3 N·m.
- Kalau dipaksa viskos saja (log decrement 10 siklus pertama): c ≈ 1.1e-3 N·m·s/rad (ζ ≈ 0.014).
- Nilai model sekarang c = 4.5e-3 (ζ ≈ 0.056) berasal dari ayunan kecil 5–12° (4 Des). c ekuivalen bergantung amplitudo karena gesekannya Coulomb; torsi Coulomb konsisten ~1.5–1.6e-3 N·m di kedua uji.

## T2 bersih – stabilisasi tanpa sentuhan (k 1, ~20 s, 3 run per skema)
Statistik dihitung setelah 2 s pertama. Rata-rata 3 run:

| Skema | θ RMS | x mean | x p-p | u RMS | ganti tanda u /s | saturasi |
|---|---|---|---|---|---|---|
| 1 PP | 0.90° | −3.6 cm | 8.5 cm | 2.43 V | ~36 | ~0% |
| 2 PP+obs | 0.56° | −1.4 cm | 3.8 cm | 1.34 V | ~5 | 0% |
| 3 LQR | 0.47° | −2.1 cm | 3.0 cm | 4.76 V | ~82 | ~9% |

File: T2/T2_bersih_{PP,PPObs,LQR}_run1..3.txt. Semua x mean negatif (cart cenderung ke kiri).
