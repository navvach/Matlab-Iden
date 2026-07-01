%% SCRIPT UTAMA: SIMULASI INTERACTING TWIN-TANK SYSTEM
clear; clc; close all;

% =========================================================================
% 1. INPUT VARIABLE (Parameter Fisis Sistem & Kondisi Awal)
% =========================================================================
A1 = 113.0973;      % Luas penampang Tangki 1 (cm^2)
A2 = 113.0973;      % Luas penampang Tangki 2 (cm^2)
alpha1 = 387.3;     % Konstanta katup interaksi antar-tangki
alpha2 = 212.13;    % Konstanta katup pembuangan dasar Tangki 2

h1_0 = 10.4;        % Initial Condition Integrator Tangki 1 (cm)
h2_0 = 8.0;         % Initial Condition Integrator Tangki 2 (cm)

t_sim = 15;         % Durasi jalannya simulasi (menit)
model_name = 'untitled2'; % KUNCI: Sudah diarahkan langsung ke file Simulink lu


% =========================================================================
% 2. PROSES & HUBUNGKAN (Sintaks Tunggal - Anti Gagal Semua Versi MATLAB)
% =========================================================================
fprintf('Menghubungkan ke model %s.slx...\n', model_name);
load_system(model_name);

fprintf('Memulai proses simulasi...\n');
% Hanya meminta 1 output objek 'out' agar kebal dari error "Too many output arguments"
out = sim(model_name, 'StopTime', num2str(t_sim));

% Ekstraksi data waktu simulasi
t_data = out.tout;

% Ekstraksi data tinggi air dengan sistem pendeteksi format otomatis
if isa(out.yout, 'Simulink.SimulationData.Dataset')
    % Jika format default Simulink lu adalah Dataset
    h1_data = out.yout.get(1).Values.Data;
    h2_data = out.yout.get(2).Values.Data;
elseif isstruct(out.yout)
    % Jika format default Simulink lu adalah Structure
    h1_data = out.yout.signals(1).values;
    h2_data = out.yout.signals(2).values;
else
    % Jika format default Simulink lu adalah Matriks/Array biasa
    h1_data = out.yout(:, 1);
    h2_data = out.yout(:, 2);
end

fprintf('Proses komputasi selesai! Data h1 dan h2 sukses ditarik.\n');


% =========================================================================
% 3. TAMPILKAN (Visualisasi Grafik Trend)
% =========================================================================
figure('Name', 'Respon Sistem Tangki Ganda Non-Linear', 'NumberTitle', 'off');

% Plotting data h1 (biru) dan h2 (merah putus-putus) terhadap waktu
plot(t_data, h1_data, 'b-', 'LineWidth', 2); hold on;
plot(t_data, h2_data, 'r--', 'LineWidth', 2);

% Aturan kosmetik grafik luar
grid on;
xlabel('Waktu (menit)', 'FontWeight', 'bold');
ylabel('Ketinggian Air (cm)', 'FontWeight', 'bold');
title('Grafik Respon Dinamis Transien Tinggi Cairan');
legend('Tangki 1 (h1)', 'Tangki 2 (h2)', 'Location', 'Best');