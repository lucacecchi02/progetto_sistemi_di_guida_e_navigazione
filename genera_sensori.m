clear; clc; close all;

%% 1. Caricamento Ground Truth dal Passo 3
load('ground_truth_uav.mat'); % time, ST, fs_imu, g, g_n, stazioni, pos_f, vel_n_f, acc_n_f, rpy, pqr, rm_all
N = length(time);

% Fissa il generatore casuale per riproducibilità
rng(42, 'twister');

%% 2. Parametri dei sensori reali (dal Passo 1)
% Campo geomagnetico di riferimento a Pisa in NED [uT]
m_n = [23.2; 1.4; 40.3];

% Bias reale costante degli accelerometri in assi corpo [m/s^2]
b_a_true = [0.035; -0.045; 0.025];

% Frequenze di campionamento [Hz] e fattori di decimazione rispetto a fs_imu = 200 Hz
fs_mag = 100;  dec_mag = round(fs_imu / fs_mag);   % ogni 2 campioni (0.01 s)
fs_alt = 20;   dec_alt = round(fs_imu / fs_alt);   % ogni 10 campioni (0.05 s)
fs_bo  = 2;    dec_bo  = round(fs_imu / fs_bo);    % ogni 100 campioni (0.50 s)

% Deviazioni standard discrete dei rumori bianchi (da datasheet)
sigma_acc = 0.0319;          % [m/s^2]  (Bosch BMI088 @ 200 Hz)
sigma_gyr = 3.46e-3;         % [rad/s]  (Bosch BMI088 @ 200 Hz)
sigma_mag = 0.30;            % [uT]     (ST LIS3MDL @ 100 Hz)
sigma_alt = 0.25;            % [m]      (Bosch BMP388 @ 20 Hz)
sigma_bo  = deg2rad(0.7);    % [rad]    (Direction-Finding BO @ 2 Hz)

%% 3. Sintesi misure ideali e rumorose IMU (200 Hz)
f_b_id = zeros(N, 3);
for k = 1:N
    Cnb = rm_all(:, :, k);   % C_n^b: ruota da NED a Body
    f_b_id(k, :) = (Cnb * (acc_n_f(k, :).' - g_n)).';
end
acc   = f_b_id;    % IDEALE: bias e rumore li aggiunge "basic sensor model ACC"
vel_n = vel_n_f;   % Ground truth velocità
pos   = pos_f;     % Ground truth posizione
w_b_id = pqr; % Velocità angolari ideali in terna corpo [rad/s]

% Aggiunta di bias costante b_a (solo accelerometro) e rumore bianco gaussiano
f_b_meas = f_b_id + b_a_true.' + sigma_acc * randn(N, 3);
w_b_meas = w_b_id + sigma_gyr * randn(N, 3);

%% 4. Sintesi misure Magnetometro (100 Hz)
idx_mag  = 1:dec_mag:N;
time_mag = time(idx_mag);
N_mag    = length(idx_mag);

m_b_id = zeros(N_mag, 3);
for i = 1:N_mag
    Cnb = rm_all(:, :, idx_mag(i));
    m_b_id(i, :) = (Cnb * m_n).';
end
m_b_meas = m_b_id + sigma_mag * randn(N_mag, 3);

%% 5. Sintesi misure Barometro / Altimetro (20 Hz)
idx_alt  = 1:dec_alt:N;
time_alt = time(idx_alt);
N_alt    = length(idx_alt);

z_alt_id   = pos_f(idx_alt, 3); % Coordinata p_D [m]
z_alt_meas = z_alt_id + sigma_alt * randn(N_alt, 1);

%% 6. Sintesi misure Bearing-Only verso le 3 stazioni fisse (2 Hz)
idx_bo  = 1:dec_bo:N;
time_bo = time(idx_bo);
N_bo    = length(idx_bo);
n_staz  = size(stazioni, 1);

wrap_pi = @(a) mod(a + pi, 2*pi) - pi;

alpha_bo_id   = zeros(N_bo, n_staz);
alpha_bo_meas = zeros(N_bo, n_staz);

for s = 1:n_staz
    dN_s = stazioni(s, 1) - pos_f(idx_bo, 1);
    dE_s = stazioni(s, 2) - pos_f(idx_bo, 2);
    alpha_bo_id(:, s)   = atan2(dE_s, dN_s);
    alpha_bo_meas(:, s) = wrap_pi(alpha_bo_id(:, s) + sigma_bo * randn(N_bo, 1));
end

%% 7. Verifiche numeriche di coerenza dei sensori
err_f_mean = mean(f_b_meas - f_b_id, 1);
err_w_std  = std(w_b_meas - w_b_id, 0, 1);
err_m_std  = std(m_b_meas - m_b_id, 0, 1);
err_z_std  = std(z_alt_meas - z_alt_id);
err_bo_std = rad2deg(std(wrap_pi(alpha_bo_meas - alpha_bo_id), 0, 1));

fprintf('--- VERIFICA SENSORI MULTI-RATE (PASSO 4) ---\n');
fprintf('Campioni IMU (200 Hz)          : %d\n', N);
fprintf('Campioni Magnetometro (100 Hz) : %d\n', N_mag);
fprintf('Campioni Barometro (20 Hz)     : %d\n', N_alt);
fprintf('Campioni Bearing-Only (2 Hz)   : %d\n', N_bo);
fprintf('Media (f_meas - f_id) [m/s^2]  : [%.4f, %.4f, %.4f] (atteso b_a = [%.3f, %.3f, %.3f])\n', ...
    err_f_mean, b_a_true);
fprintf('Std rumore giroscopio [rad/s]  : [%.4e, %.4e, %.4e] (atteso %.4e)\n', err_w_std, sigma_gyr);
fprintf('Std rumore magnetometro [uT]   : [%.4f, %.4f, %.4f] (atteso %.2f)\n', err_m_std, sigma_mag);
fprintf('Std rumore barometro [m]       : %.4f (atteso %.2f)\n', err_z_std, sigma_alt);
fprintf('Std rumore bearing [deg]       : [%.2f, %.2f, %.2f] (atteso %.2f)\n', err_bo_std, rad2deg(sigma_bo));

%% 8. Grafici di confronto: Misure Ideali vs Misurate
figure('Name', 'IMU e Magnetometro: Ideali vs Misurate', 'Color', 'w');
subplot(3,1,1);
plot(time, f_b_meas, '.', 'MarkerSize', 2); hold on; grid on;
plot(time, f_b_id, 'k-', 'LineWidth', 1.1);
ylabel('f^b [m/s^2]');
title('Accelerometro (200 Hz, con bias b_a + rumore) vs Ideale');
legend('f_x meas','f_y meas','f_z meas','Ideali');

subplot(3,1,2);
plot(time, w_b_meas, '.', 'MarkerSize', 2); hold on; grid on;
plot(time, w_b_id, 'k-', 'LineWidth', 1.1);
ylabel('\omega^b [rad/s]');
title('Giroscopio (200 Hz, solo rumore) vs Ideale');

subplot(3,1,3);
plot(time_mag, m_b_meas, '.', 'MarkerSize', 3); hold on; grid on;
plot(time_mag, m_b_id, 'k-', 'LineWidth', 1.1);
xlabel('Tempo [s]'); ylabel('m^b [\muT]');
title('Magnetometro (100 Hz, LIS3MDL) vs Ideale');

figure('Name', 'Aiding Lento: Bearing-Only (2 Hz) e Barometro (20 Hz)', 'Color', 'w');
subplot(2,1,1);
plot(time_bo, rad2deg(alpha_bo_meas), 'o', 'MarkerSize', 3.5); hold on; grid on;
plot(time_bo, rad2deg(alpha_bo_id), '-', 'LineWidth', 1.2);
ylabel('Bearing \alpha_i [deg]');
title('Misure Bearing-Only verso le 3 Stazioni (2 Hz)');
legend('\alpha_1 meas','\alpha_2 meas','\alpha_3 meas','\alpha_1 id','\alpha_2 id','\alpha_3 id','Location','best');

subplot(2,1,2);
plot(time_alt, z_alt_meas, '.', 'MarkerSize', 5); hold on; grid on;
plot(time_alt, z_alt_id, 'k-', 'LineWidth', 1.3);
xlabel('Tempo [s]'); ylabel('p_D [m]');
title('Misura Barometro / Quota NED (20 Hz)');
legend('p_D misurata', 'p_D ideale');

%% 9. Salvataggio dataset sensori per Passo 5 (Meccanizzazione) e Passo 6 (EKF)
save('sensor_data_uav.mat', ...
     'time', 'ST', 'fs_imu', 'g', 'g_n', 'm_n', 'stazioni', 'b_a_true', ...
     'pos_f', 'vel_n_f', 'acc_n_f', 'rpy', 'pqr', ...
     'f_b_id', 'w_b_id', 'f_b_meas', 'w_b_meas', ...
     'fs_mag', 'dec_mag', 'idx_mag', 'time_mag', 'm_b_id', 'm_b_meas', ...
     'fs_alt', 'dec_alt', 'idx_alt', 'time_alt', 'z_alt_id', 'z_alt_meas', ...
     'fs_bo',  'dec_bo',  'idx_bo',  'time_bo',  'alpha_bo_id', 'alpha_bo_meas', ...
     'sigma_acc', 'sigma_gyr', 'sigma_mag', 'sigma_alt', 'sigma_bo', 'acc', 'vel_n', 'pos' );