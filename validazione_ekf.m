%% VALIDAZIONE FINALE EKF 12 STATI (C-F-E-Ag-DAM-BO) - PASSO 7
% Tabella RMSE completa (Open-Loop vs EKF), consistenza +/- 3*sigma ed export figure

clc; close all;

% Carica i dati salvati se non sono già nel Workspace
if ~exist('X_hat_out', 'var') && exist('risultati_ekf_uav.mat', 'file')
    load('risultati_ekf_uav.mat');
end
if ~exist('pos_f', 'var')
    load('sensor_data_uav.mat');
end

% Estrae le uscite Simulink sia da Workspace diretto sia da oggetto 'out'
if exist('out', 'var') && isa(out, 'Simulink.SimulationOutput')
    if isprop(out, 'X_hat_out'), X_hat_out = out.X_hat_out; end
    if isprop(out, 'P_out'),     P_out     = out.P_out;     end
    if isprop(out, 'pos_mech'),  pos_mech  = out.pos_mech;  end
    if isprop(out, 'vel_mech'),  vel_mech  = out.vel_mech;  end
    if isprop(out, 'rpy_mech'),  rpy_mech  = out.rpy_mech;  end
end

assert(exist('X_hat_out', 'var') && exist('P_out', 'var'), ...
    'Variabili X_hat_out e P_out non trovate nel Workspace.');

% Cartella di output per le figure della relazione
out_dir = 'figure_relazione';
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

% Converte timeseries / struct Simulink in array numerici N x M e 12 x 12 x N
N = length(time);
X_hat_num = estrai_serie(X_hat_out, 12, N);
P_num     = estrai_cov(P_out, 12, N);

wrap_pi = @(a) mod(a + pi, 2*pi) - pi;

%% 1. Costruzione Ground Truth completa (N x 12) ed Errori di Stima
X_true = [pos_f, vel_n_f, rpy, repmat(b_a_true.', N, 1)];

err_ekf = X_true - X_hat_num;
err_ekf(:, 7:9) = wrap_pi(err_ekf(:, 7:9));

sigma_ekf = zeros(N, 12);
for k = 1:N
    sigma_ekf(k, :) = sqrt(max(diag(P_num(:, :, k)), 0)).';
end
banda_3s = 3 * sigma_ekf;

%% 2. Tabella RMSE: Meccanizzazione Open-Loop vs EKF
rmse_ekf = sqrt(mean(err_ekf.^2, 1));

has_pos_ol = exist('pos_mech', 'var');
has_vel_ol = exist('vel_mech', 'var');
has_rpy_ol = exist('rpy_mech', 'var');

if has_pos_ol
    pos_mech_num = estrai_serie(pos_mech, 3, N);
    rmse_pos_ol  = sqrt(mean((pos_f - pos_mech_num).^2, 1));
else
    rmse_pos_ol  = nan(1, 3);
end

if has_vel_ol
    vel_mech_num = estrai_serie(vel_mech, 3, N);
    rmse_vel_ol  = sqrt(mean((vel_n_f - vel_mech_num).^2, 1));
else
    rmse_vel_ol  = nan(1, 3);
end

if has_rpy_ol
    rpy_mech_num = estrai_serie(rpy_mech, 3, N);
    rmse_rpy_ol  = sqrt(mean(wrap_pi(rpy - rpy_mech_num).^2, 1));
else
    rmse_rpy_ol  = nan(1, 3);
end

nomi_stati = {'p_N [m]', 'p_E [m]', 'p_D [m]', ...
              'v_N [m/s]', 'v_E [m/s]', 'v_D [m/s]', ...
              'phi [deg]', 'theta [deg]', 'psi [deg]', ...
              'b_ax [m/s^2]', 'b_ay [m/s^2]', 'b_az [m/s^2]'};

rmse_ol_tab  = [rmse_pos_ol, rmse_vel_ol, rad2deg(rmse_rpy_ol), nan(1,3)];
rmse_ekf_tab = [rmse_ekf(1:6), rad2deg(rmse_ekf(7:9)), rmse_ekf(10:12)];
perc_3s      = mean(abs(err_ekf) <= banda_3s, 1) * 100;

fprintf('\n=========================================================================\n');
fprintf('  TABELLA VALIDAZIONE EKF (C-F-E-Ag-DAM-BO) vs MECCANIZZAZIONE OPEN-LOOP\n');
fprintf('=========================================================================\n');
fprintf('%-14s | %-15s | %-15s | %-14s\n', 'Stato', 'RMSE Open-Loop', 'RMSE EKF', 'Dentro +/-3s');
fprintf('-------------------------------------------------------------------------\n');
for i = 1:12
    if isnan(rmse_ol_tab(i))
        str_ol = '      N/A      ';
    else
        str_ol = sprintf('%12.4f   ', rmse_ol_tab(i));
    end
    fprintf('%-14s | %s | %12.4f    | %10.2f %%\n', ...
        nomi_stati{i}, str_ol, rmse_ekf_tab(i), perc_3s(i));
end
fprintf('=========================================================================\n');
fprintf('Bias acc finale stimato (t = %.0f s): [%.4f, %.4f, %.4f] m/s^2 (vero: [%.3f, %.3f, %.3f])\n', ...
    time(end), X_hat_num(end, 10:12), b_a_true);


%% 3. Grafici di Consistenza Statistica (Sfondo Chiaro + Export PDF/PNG)
% --- Figura 1: Posizione NED ---
fig1 = crea_figura_chiara('Consistenza 3-sigma: Posizione NED');
lbl_pos = {'e_{pN} [m]', 'e_{pE} [m]', 'e_{pD} [m]'};
for i = 1:3
    subplot(3,1,i);
    plot(time, err_ekf(:, i), 'b-', 'LineWidth', 1.1); hold on; grid on;
    plot(time,  banda_3s(:, i), 'r--', 'LineWidth', 1.0);
    plot(time, -banda_3s(:, i), 'r--', 'LineWidth', 1.0);
    ylabel(lbl_pos{i});
    if i == 1
        title('Errore di Stima Posizione NED e Bande di Confidenza \pm3\sigma');
        legend('Errore EKF', '\pm3\sigma', 'Location', 'best');
    end
end
xlabel('Tempo [s]');
esporta_figura(fig1, out_dir, 'fig1_consistenza_posizione');

% --- Figura 2: Velocità NED ---
fig2 = crea_figura_chiara('Consistenza 3-sigma: Velocità NED');
lbl_vel = {'e_{vN} [m/s]', 'e_{vE} [m/s]', 'e_{vD} [m/s]'};
for i = 1:3
    idx = i + 3;
    subplot(3,1,i);
    plot(time, err_ekf(:, idx), 'b-', 'LineWidth', 1.1); hold on; grid on;
    plot(time,  banda_3s(:, idx), 'r--', 'LineWidth', 1.0);
    plot(time, -banda_3s(:, idx), 'r--', 'LineWidth', 1.0);
    ylabel(lbl_vel{i});
    if i == 1
        title('Errore di Stima Velocità NED e Bande di Confidenza \pm3\sigma');
        legend('Errore EKF', '\pm3\sigma', 'Location', 'best');
    end
end
xlabel('Tempo [s]');
esporta_figura(fig2, out_dir, 'fig2_consistenza_velocita');

% --- Figura 3: Assetto di Eulero ---
fig3 = crea_figura_chiara('Consistenza 3-sigma: Assetto Eulero');
lbl_att = {'e_{\phi} [deg]', 'e_{\theta} [deg]', 'e_{\psi} [deg]'};
for i = 1:3
    idx = i + 6;
    subplot(3,1,i);
    plot(time, rad2deg(err_ekf(:, idx)), 'b-', 'LineWidth', 1.1); hold on; grid on;
    plot(time,  rad2deg(banda_3s(:, idx)), 'r--', 'LineWidth', 1.0);
    plot(time, -rad2deg(banda_3s(:, idx)), 'r--', 'LineWidth', 1.0);
    ylabel(lbl_att{i});
    if i == 1
        title('Errore di Stima Assetto (Eulero ZYX) e Bande di Confidenza \pm3\sigma');
        legend('Errore EKF', '\pm3\sigma', 'Location', 'best');
    end
end
xlabel('Tempo [s]');
esporta_figura(fig3, out_dir, 'fig3_consistenza_assetto');

% --- Figura 4: Bias Accelerometro ---
fig4 = crea_figura_chiara('Consistenza 3-sigma: Bias Accelerometro');
lbl_ba = {'e_{bax} [m/s^2]', 'e_{bay} [m/s^2]', 'e_{baz} [m/s^2]'};
for i = 1:3
    idx = i + 9;
    subplot(3,1,i);
    plot(time, err_ekf(:, idx), 'b-', 'LineWidth', 1.1); hold on; grid on;
    plot(time,  banda_3s(:, idx), 'r--', 'LineWidth', 1.0);
    plot(time, -banda_3s(:, idx), 'r--', 'LineWidth', 1.0);
    ylabel(lbl_ba{i});
    if i == 1
        title('Errore di Stima Bias Accelerometro e Bande di Confidenza \pm3\sigma');
        legend('Errore EKF', '\pm3\sigma', 'Location', 'best');
    end
end
xlabel('Tempo [s]');
esporta_figura(fig4, out_dir, 'fig4_consistenza_bias');

% --- Figura 5: Confronto Traiettoria 2D (Ground Truth vs EKF vs Open-Loop) ---
if has_pos_ol
    fig5 = crea_figura_chiara('Confronto Traiettoria Orizzontale NE');
    stazioni = [ 340,  -20;   % Stazione 1 (Nord)
        130, -141;   % Stazione 2 (Sud-Ovest)
        130,  101 ]; % Stazione 3 (Sud-Est)
    plot(pos_f(:,2), pos_f(:,1), 'k-', 'LineWidth', 1.6); hold on; grid on; axis equal;
    plot(X_hat_num(:,2), X_hat_num(:,1), 'b-', 'LineWidth', 1.3);
    plot(pos_mech_num(:,2), pos_mech_num(:,1), 'r--', 'LineWidth', 1.2);
    plot(stazioni(:,2), stazioni(:,1), 'g^', 'MarkerSize', 9, 'MarkerFaceColor', 'g');
    xlabel('Est p_E [m]'); ylabel('Nord p_N [m]');
    title('Traiettoria Orizzontale NED: Ground Truth, EKF e Meccanizzazione Open-Loop');
    legend('Ground Truth', 'Stima EKF (12 stati)', 'Meccanizzazione Open-Loop', 'Stazioni Bearing-Only', 'Location', 'best');
    esporta_figura(fig5, out_dir, 'fig5_traiettoria_confronto');
end

fprintf('Figure esportate in formato PDF e PNG nella cartella: %s/\n', out_dir);

%% ========================================================================
function fig = crea_figura_chiara(nome_finestra)
    fig = figure('Name', nome_finestra, 'Color', 'w', 'Position', [100, 100, 850, 620]);
    try
        theme(fig, 'light');
    catch
    end
end

function esporta_figura(fig, cartella, nome_base)
    exportgraphics(fig, fullfile(cartella, [nome_base, '.pdf']), 'ContentType', 'vector');
    exportgraphics(fig, fullfile(cartella, [nome_base, '.png']), 'Resolution', 300);
end

function d = estrai_serie(v, n_cols, N)
    if isa(v, 'timeseries')
        d = v.Data;
    elseif isstruct(v) && isfield(v, 'signals')
        d = v.signals.values;
    else
        d = v;
    end
    d = squeeze(d);
    if size(d, 1) == n_cols && size(d, 2) == N
        d = d.';
    end
end

function d = estrai_cov(v, n_states, N)
    if isa(v, 'timeseries')
        d = v.Data;
    elseif isstruct(v) && isfield(v, 'signals')
        d = v.signals.values;
    else
        d = v;
    end
    if size(d, 1) == N && size(d, 2) == n_states && size(d, 3) == n_states
        d = permute(d, [2, 3, 1]);
    end
end

function d = estrai_serie_loc(v, N)
    if isa(v, 'timeseries'), d = v.Data;
    elseif isstruct(v) && isfield(v, 'signals'), d = v.signals.values;
    else, d = v; end
    d = squeeze(d);
    if size(d, 2) == N && size(d, 1) ~= N, d = d.'; end
end