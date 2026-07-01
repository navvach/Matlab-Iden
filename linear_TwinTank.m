%% ============================================================
%  LINEARISASI SISTEM INTERACTING TWIN-TANK (NONLINIER)
%  Model fisik   :
%     A1*dh1/dt = qi - alpha1*sqrt(h1-h2)
%     A2*dh2/dt = alpha1*sqrt(h1-h2) - alpha2*sqrt(h2)
%  Metode        : Linearisasi Taylor (Jacobian) di titik operasi
% ============================================================
clear; clc; close all;

%% ==========================================================
%  BAGIAN 1: PARAMETER FISIK (sesuai plant_tangki.m)
% ===========================================================
A1     = 113.0973;   % [cm^2] luas penampang tangki 1
A2     = 113.0973;   % [cm^2] luas penampang tangki 2
alpha1 = 387.3;       % konstanta katup interaksi (tangki1 -> tangki2)
alpha2 = 212.13;      % konstanta katup pembuangan dasar tangki 2

fprintf('=== PARAMETER FISIK ===\n');
fprintf('A1=%.4f cm^2 | A2=%.4f cm^2 | alpha1=%.4f | alpha2=%.4f\n\n', ...
        A1, A2, alpha1, alpha2);

%% ==========================================================
%  BAGIAN 2: TENTUKAN TITIK OPERASI (STEADY-STATE)
%  Pilih qi_bar (input operasi), lalu cari h1_bar, h2_bar
%  yang memenuhi kondisi dh1/dt = dh2/dt = 0
% ===========================================================
qi_bar = 150;   % [cm^3/min atau sesuai satuan qi di plant] - SESUAIKAN

fprintf('=== MENCARI TITIK OPERASI (qi_bar = %.2f) ===\n', qi_bar);

% Persamaan kesetimbangan (steady-state):
%   qi_bar = alpha1*sqrt(h1-h2)        ... (i)
%   alpha1*sqrt(h1-h2) = alpha2*sqrt(h2) ... (ii)
% Dari (i): h1 - h2 = (qi_bar/alpha1)^2
% Dari (ii) & (i): alpha2*sqrt(h2) = qi_bar -> h2 = (qi_bar/alpha2)^2

h2_bar = (qi_bar / alpha2)^2;
delta_h_bar = (qi_bar / alpha1)^2;   % h1_bar - h2_bar
h1_bar = h2_bar + delta_h_bar;

fprintf('Titik operasi ditemukan:\n');
fprintf('  h1_bar = %.4f cm\n', h1_bar);
fprintf('  h2_bar = %.4f cm\n', h2_bar);
fprintf('  qi_bar = %.4f\n\n', qi_bar);

% Validasi: pastikan h1_bar > h2_bar > 0 (fisis valid)
if h1_bar <= h2_bar || h2_bar <= 0
    error('Titik operasi tidak valid! Coba ubah nilai qi_bar.');
end

%% ==========================================================
%  BAGIAN 3: LINEARISASI SIMBOLIK (JACOBIAN)
% ===========================================================
fprintf('=== LINEARISASI SIMBOLIK ===\n');

syms h1 h2 qi real
syms A1_s A2_s alpha1_s alpha2_s real positive

f1 = (qi - alpha1_s*sqrt(h1 - h2)) / A1_s;
f2 = (alpha1_s*sqrt(h1 - h2) - alpha2_s*sqrt(h2)) / A2_s;

% Jacobian terhadap state [h1, h2]
J_state = jacobian([f1, f2], [h1, h2]);
% Jacobian terhadap input [qi]
J_input = jacobian([f1, f2], [qi]);

fprintf('Matriks Jacobian A (simbolik):\n');
disp(J_state);
fprintf('Matriks Jacobian B (simbolik):\n');
disp(J_input);

%% ==========================================================
%  BAGIAN 4: SUBSTITUSI NUMERIK DI TITIK OPERASI
% ===========================================================
fprintf('=== SUBSTITUSI NUMERIK DI TITIK OPERASI ===\n');

A_lin = double(subs(J_state, ...
    {h1, h2, A1_s, A2_s, alpha1_s, alpha2_s}, ...
    {h1_bar, h2_bar, A1, A2, alpha1, alpha2}));

B_lin = double(subs(J_input, ...
    {h1, h2, A1_s, A2_s, alpha1_s, alpha2_s}, ...
    {h1_bar, h2_bar, A1, A2, alpha1, alpha2}));

C_lin = [0, 1];   % sensor hanya mengukur h2
D_lin = 0;

fprintf('Matriks A (linierisasi numerik):\n'); disp(A_lin);
fprintf('Matriks B (linierisasi numerik):\n'); disp(B_lin);
fprintf('Matriks C:\n'); disp(C_lin);

% Cek kestabilan (real(eig) harus negatif)
eig_A = eig(A_lin);
fprintf('Eigenvalue A: %.4f, %.4f\n', eig_A(1), eig_A(2));
if all(real(eig_A) < 0)
    fprintf('--> Sistem STABIL di titik operasi ini.\n\n');
else
    fprintf('--> PERINGATAN: Sistem TIDAK stabil di titik operasi ini!\n\n');
end

%% ==========================================================
%  BAGIAN 5: MODEL STATE-SPACE & TRANSFER FUNCTION LINIER
% ===========================================================
sys_lin_ss = ss(A_lin, B_lin, C_lin, D_lin);
sys_lin_tf = tf(sys_lin_ss);

fprintf('=== MODEL LINIER HASIL LINEARISASI ===\n');
fprintf('State-Space:\n');
sys_lin_ss
fprintf('Transfer Function (qi -> h2):\n');
sys_lin_tf

% Cek observabilitas & controlabilitas
Ob = obsv(A_lin, C_lin);
Co = ctrb(A_lin, B_lin);
fprintf('Rank Observabilitas : %d (dari %d state)\n', rank(Ob), size(A_lin,1));
fprintf('Rank Controlabilitas: %d (dari %d state)\n\n', rank(Co), size(A_lin,1));

%% ==========================================================
%  BAGIAN 6: VALIDASI - BANDINGKAN DENGAN MODEL NONLINIER ASLI
%  Simulasi ODE nonlinier vs model linier untuk small perturbation
% ===========================================================
fprintf('=== VALIDASI: NONLINIER vs LINIER ===\n');

% Fungsi ODE nonlinier
ode_nonlinear = @(t, x, qi_in) [
    (qi_in - alpha1*sqrt(max(x(1)-x(2),0))) / A1;
    (alpha1*sqrt(max(x(1)-x(2),0)) - alpha2*sqrt(max(x(2),0))) / A2
];

% Skenario: perturbasi kecil qi dari titik operasi (step +10%)
delta_qi = 0.1 * qi_bar;
qi_test  = qi_bar + delta_qi;

t_span = [0 10];  % menit
x0     = [h1_bar; h2_bar];   % mulai dari titik operasi

% --- Simulasi nonlinier (ODE45) ---
[t_nl, x_nl] = ode45(@(t,x) ode_nonlinear(t, x, qi_test), t_span, x0);
h2_nl = x_nl(:, 2);

% --- Simulasi linier (state-space, variabel deviasi) ---
t_lin = linspace(0, 10, 200)';
u_lin = delta_qi * ones(size(t_lin));   % step deviasi konstan
[H2_lin, t_lin_out] = lsim(sys_lin_ss, u_lin, t_lin);
h2_lin = H2_lin + h2_bar;   % kembalikan ke skala asli

% --- Plot perbandingan ---
figure('Name', 'Validasi Linearisasi', 'Position', [100 100 800 500]);
plot(t_nl, h2_nl, 'b-', 'LineWidth', 2, 'DisplayName', 'Nonlinier (ODE45)'); hold on;
plot(t_lin_out, h2_lin, 'r--', 'LineWidth', 2, 'DisplayName', 'Linier (hasil Jacobian)');
yline(h2_bar, 'k:', 'Titik operasi h2\_bar', 'LineWidth', 1);
xlabel('Waktu (menit)'); ylabel('h_2 (cm)');
title(sprintf('Validasi Linearisasi: \\Delta q_i = %.1f%% dari q_i\\_bar', 100*delta_qi/qi_bar));
legend('Location', 'best'); grid on;

% Hitung error maksimum (interpolasi ke grid yang sama)
h2_nl_interp = interp1(t_nl, h2_nl, t_lin_out);
err_max = max(abs(h2_nl_interp - h2_lin));
err_pct = 100 * err_max / h2_bar;
fprintf('Error maksimum (linier vs nonlinier): %.4f cm (%.2f%%)\n', err_max, err_pct);
fprintf('--> Semakin kecil delta_qi, semakin akurat linearisasi (sesuai teori Taylor).\n\n');

%% ==========================================================
%  BAGIAN 7: SIMPAN HASIL
% ===========================================================
hasil_linearisasi.A = A_lin;
hasil_linearisasi.B = B_lin;
hasil_linearisasi.C = C_lin;
hasil_linearisasi.D = D_lin;
hasil_linearisasi.titik_operasi = struct('h1_bar', h1_bar, 'h2_bar', h2_bar, 'qi_bar', qi_bar);
hasil_linearisasi.sys_ss = sys_lin_ss;
hasil_linearisasi.sys_tf = sys_lin_tf;
hasil_linearisasi.eigenvalue = eig_A;
hasil_linearisasi.error_validasi_persen = err_pct;

assignin('base', 'hasil_linearisasi', hasil_linearisasi);
fprintf('=== Hasil tersimpan di variabel: hasil_linearisasi ===\n');
fprintf('=== SELESAI ===\n');