%% ESPORTAZIONE GRAFICI SINGOLI PER RELAZIONE SGN (C-F-E-Ag-DAM-BO)
% Genera 1 file PDF (vettoriale) + PNG (300 dpi) per ogni singolo grafico,
% organizzati in 5 sottocartelle dentro figure_relazione/.

clc; close all;

%% 1. Caricamento dati (Workspace / out Simulink / file .mat)
if ~exist('out', 'var') && ~exist('X_hat_out', 'var') && exist('risultati_ekf_uav.mat', 'file')
    load('risultati_ekf_uav.mat');
end
if ~exist('pos_f', 'var') && exist('sensor_data_uav.mat', 'file')
    load('sensor_data_uav.mat');
end
if ~exist('acc_n', 'var') && exist('ground_truth_uav.mat', 'file')
    S_gt = load('ground_truth_uav.mat');
    if isfield(S_gt, 'acc_n'), acc_n = S_gt.acc_n; end
end

% Estrazione automatica da Simulink.SimulationOutput 'out' (inclusi alias)
out_obj = [];
if exist('out', 'var') && isa(out, 'Simulink.SimulationOutput')
    out_obj = out;
end

X_hat_out   = trova_segnale(out_obj, {'X_hat_out', 'x_hat'});
P_out       = trova_segnale(out_obj, {'P_out', 'P_hat'});

pos_mech    = trova_segnale(out_obj, {'pos_mech', 'pos_ol'});
vel_mech    = trova_segnale(out_obj, {'vel_mech', 'vel_ol'});
rpy_mech    = trova_segnale(out_obj, {'rpy_mech', 'rpy_ol'});

pos_mech_id = trova_segnale(out_obj, {'pos_mech_id', 'pos_mech_exact', 'pos_id', 'pos_exact'});
vel_mech_id = trova_segnale(out_obj, {'vel_mech_id', 'vel_mech_exact', 'vel_id', 'vel_exact'});
rpy_mech_id = trova_segnale(out_obj, {'rpy_mech_id', 'rpy_mech_exact', 'rpy_id', 'rpy_exact'});

Acc_meas    = trova_segnale(out_obj, {'Acc_meas', 'acc_meas'});
Omega_meas  = trova_segnale(out_obj, {'Omega_meas', 'omega_meas', 'Gyro_meas'});
mag_meas    = trova_segnale(out_obj, {'mag_meas', 'Mag_meas'});
Baro_meas   = trova_segnale(out_obj, {'Baro_meas', 'baro_meas'});
BO_meas     = trova_segnale(out_obj, {'BO_meas', 'bo_meas'});

assert(~isempty(X_hat_out), 'Variabile X_hat_out non trovata: esegui Simulink o carica risultati_ekf_uav.mat.');

has_ol = ~isempty(pos_mech) && ~isempty(vel_mech) && ~isempty(rpy_mech);
has_id = ~isempty(pos_mech_id) && ~isempty(vel_mech_id) && ~isempty(rpy_mech_id);

fprintf('--- RIEPILOGO SEGNALI RILEVATI ---\n');
fprintf('Stima EKF (X_hat_out)        : %s\n', stato_str(~isempty(X_hat_out)));
fprintf('Covarianza EKF (P_out)       : %s\n', stato_str(~isempty(P_out)));
fprintf('Meccanizzazione Reale        : %s\n', stato_str(has_ol));
fprintf('Meccanizzazione Ideale       : %s\n', stato_str(has_id));
fprintf('Misure Simulink (Acc/Gyro)   : %s / %s\n', stato_str(~isempty(Acc_meas)), stato_str(~isempty(Omega_meas)));
fprintf('Misure Simulink (Mag/Baro/BO): %s / %s / %s\n', ...
    stato_str(~isempty(mag_meas)), stato_str(~isempty(Baro_meas)), stato_str(~isempty(BO_meas)));

%% 2. Preparazione cartelle di output e serie temporali
root_dir = 'figure_relazione';
dirs = {'01_traiettoria', '02_meccanizzazione', '03_ekf_tracking', ...
        '04_consistenza_3sigma', '05_sensori_grezzi'};
for k = 1:numel(dirs)
    d = fullfile(root_dir, dirs{k});
    if ~exist(d, 'dir'), mkdir(d); end
end

time    = time(:);
N       = length(time);
T_end   = time(end);
xl_fin      = [max(0, T_end - 40), T_end]; % Ultimi 40 s (620-660 s) per zoom assetto open-loop
xl_pos_id   = [T_end - 0.10, T_end];       % Ultimi 0.10 s (659.90-660.00 s) per posizioni ideali
xl_vel_id   = [606.86, 606.91];            % Ultimo rettilineo a regime (0.05 s) per velocità ideali
xl_pD_zoom  = [629, 654];                  % Zoom quota EKF vs barometro (25 s a quota costante)
xl_vel_zoom = [0, 60];                     % Zoom velocità EKF (transitorio iniziale)
xl_att_zoom  = [0, 60];                    % Zoom rollio e beccheggio EKF (transitorio iniziale)
xl_psi_zoom  = [50, 70];                   % Zoom imbardata EKF (primo rettilineo)
yl_err3s_phi = [-1.0, 1.0];                % Limite Y [deg] per err3s_phi (taglia picco iniziale)
yl_err3s_psi = [-1.2, 1.2];                % Limite Y [deg] per err3s_psi (usa [-1.5, 1.5] se vuoi più margine)
wrap_pi = @(a) mod(a + pi, 2*pi) - pi;

pos_true = estrai_serie(pos_f, N);
vel_true = estrai_serie(vel_n_f, N);
rpy_true = estrai_serie(rpy, N);
X_hat    = estrai_serie(X_hat_out, N);

if has_ol
    pos_ol = estrai_serie(pos_mech, N);
    vel_ol = estrai_serie(vel_mech, N);
    rpy_ol = estrai_serie(rpy_mech, N);
end
if has_id
    pos_id = estrai_serie(pos_mech_id, N);
    vel_id = estrai_serie(vel_mech_id, N);
    rpy_id = estrai_serie(rpy_mech_id, N);
end

% Coordinate NED definitive delle 3 stazioni (inclusa quota p_D)
if ~exist('stazioni', 'var') || size(stazioni, 2) < 3
    stazioni = [  80, -110,  -8;
                 205,  130, -15;
                 330,  -95, -10 ];
end

% Estrazione misura barometrica a 20 Hz (per plot sensore e overlay su p_D EKF)
[t_baro, z_baro] = estrai_multirate(Baro_meas, time, N, 1, 'z_alt_meas', 'time_alt');

assi_n = {'N', 'E', 'D'};
nomi_p = {'pN', 'pE', 'pD'};
tit_p  = {'Posizione Nord (p_N)', 'Posizione Est (p_E)', 'Posizione Down (p_D)'};
nomi_v = {'vN', 'vE', 'vD'};
tit_v  = {'Velocità Nord (v_N)', 'Velocità Est (v_E)', 'Velocità Down (v_D)'};
nomi_a = {'phi', 'theta', 'psi'};
tit_a  = {'Rollio (\phi)', 'Beccheggio (\theta)', 'Imbardata (\psi)'};

%% ========================================================================
%  01. TRAIETTORIA DI RIFERIMENTO (1 grafico = 1 file)
%  ========================================================================
d1 = fullfile(root_dir, '01_traiettoria');

% Traiettoria 3D NED + 3 stazioni BO
fig = nuova_fig([100, 100, 780, 540]);
plot3(pos_true(:,2), pos_true(:,1), pos_true(:,3), 'b-', 'LineWidth', 1.6); hold on;
plot3(pos_true(1,2), pos_true(1,1), pos_true(1,3), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 7);
plot3(pos_true(end,2), pos_true(end,1), pos_true(end,3), 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
plot3(stazioni(:,2), stazioni(:,1), stazioni(:,3), 'k^', 'MarkerSize', 9, 'MarkerFaceColor', 'y');
for i = 1:3
    text(stazioni(i,2)+12, stazioni(i,1)+12, stazioni(i,3), ...
        sprintf('Stazione %d', i), 'FontWeight', 'bold');
end
set(gca, 'ZDir', 'reverse'); grid on; view(40, 26);
xlabel('Est p_E [m]'); ylabel('Nord p_N [m]'); zlabel('Down p_D [m]');
title('Traiettoria 3D UAV Double-Grid in Terna NED e Stazioni Bearing-Only');
legend('Traiettoria UAV', sprintf('Start (%.0f m)', -pos_true(1,3)), ...
    sprintf('End (%.0f m)', -pos_true(end,3)), 'Stazioni BO', 'Location', 'best');
salva_fig(fig, d1, 'traj_3d_uav');

for i = 1:3
    salva_singola(time, pos_true(:,i), 'Posizione [m]', [tit_p{i} ' di Riferimento'], d1, ['ref_' nomi_p{i}]);
    salva_singola(time, vel_true(:,i), 'Velocità [m/s]', [tit_v{i} ' di Riferimento'], d1, ['ref_' nomi_v{i}]);
    if i == 3
        ang_ref = rad2deg(unwrap(rpy_true(:,i)));   % evita salti +/-180 deg su psi
    else
        ang_ref = rad2deg(wrap_pi(rpy_true(:,i)));
    end
    salva_singola(time, ang_ref, 'Angolo [deg]', [tit_a{i} ' di Riferimento'], d1, ['ref_' nomi_a{i}]);
end

% Accelerazione grezza vs filtrata (se disponibile)
if exist('acc_n', 'var') && exist('acc_n_f', 'var')
    acc_raw = estrai_serie(acc_n, N);
    acc_flt = estrai_serie(acc_n_f, N);
    for i = 1:3
        fig = nuova_fig();
        plot(time, acc_raw(:,i), 'Color', [0.72 0.72 0.72], 'LineWidth', 1.0); hold on; grid on;
        plot(time, acc_flt(:,i), 'b-', 'LineWidth', 1.4);
        xlabel('Tempo [s]'); ylabel(sprintf('a_%s [m/s^2]', assi_n{i}));
        title(sprintf('Accelerazione %s: Grezza (spline) vs Filtrata', assi_n{i}));
        legend('Grezza', 'Filtrata (2° ordine)', 'Location', 'best');
        salva_fig(fig, d1, sprintf('ref_acc_%s_filtrata', assi_n{i}));
    end
end

%% ========================================================================
%  02. MECCANIZZAZIONE OPEN-LOOP (Reale vs Ideale + Zoom)
%  ========================================================================
d2 = fullfile(root_dir, '02_meccanizzazione');
if has_ol
    for i = 1:3
        % Posizione: completo + zoom 0-80 s + zoom finale meccanizzazione ideale
        plot_mecc(time, pos_true(:,i), pos_ol(:,i), cond_col(has_id, pos_id, i), ...
            'Posizione [m]', ['Meccanizzazione ' tit_p{i}], d2, ['mec_' nomi_p{i} '_full'], []);
        plot_mecc(time, pos_true(:,i), pos_ol(:,i), cond_col(has_id, pos_id, i), ...
            'Posizione [m]', ['Meccanizzazione ' tit_p{i} ' (Zoom 0-80 s)'], d2, ['mec_' nomi_p{i} '_zoom'], [0 80]);
        if has_id
            plot_mecc_id_zoom(time, pos_true(:,i), pos_id(:,i), ...
                'Posizione [m]', ['Meccanizzazione Ideale ' tit_p{i}], ...
                d2, ['mec_' nomi_p{i} '_id_zoom'], xl_pos_id);
        end

        % Velocità: completo + zoom 0-80 s + zoom finale meccanizzazione ideale
        plot_mecc(time, vel_true(:,i), vel_ol(:,i), cond_col(has_id, vel_id, i), ...
            'Velocità [m/s]', ['Meccanizzazione ' tit_v{i}], d2, ['mec_' nomi_v{i} '_full'], []);
        plot_mecc(time, vel_true(:,i), vel_ol(:,i), cond_col(has_id, vel_id, i), ...
            'Velocità [m/s]', ['Meccanizzazione ' tit_v{i} ' (Zoom 0-80 s)'], d2, ['mec_' nomi_v{i} '_zoom'], [0 80]);
        if has_id
            plot_mecc_id_zoom(time, vel_true(:,i), vel_id(:,i), ...
                'Velocità [m/s]', ['Meccanizzazione Ideale ' tit_v{i}], ...
                d2, ['mec_' nomi_v{i} '_id_zoom'], xl_vel_id);
        end

        % Assetto: completo + zoom finale (unwrap su psi per evitare salti +/-180 deg)
        if i == 3
            yt = rad2deg(unwrap(rpy_true(:,i)));
            yo = yt + rad2deg(wrap_pi(rpy_ol(:,i) - rpy_true(:,i)));
            yi = [];
            if has_id, yi = yt + rad2deg(wrap_pi(rpy_id(:,i) - rpy_true(:,i))); end
        else
            yt = rad2deg(wrap_pi(rpy_true(:,i)));
            yo = rad2deg(wrap_pi(rpy_ol(:,i)));
            yi = [];
            if has_id, yi = rad2deg(wrap_pi(rpy_id(:,i))); end
        end
        plot_mecc(time, yt, yo, yi, 'Angolo [deg]', ['Meccanizzazione ' tit_a{i}], d2, ['mec_' nomi_a{i} '_full'], []);
        plot_mecc(time, yt, yo, yi, 'Angolo [deg]', ...
            sprintf('Meccanizzazione %s (Zoom %.0f-%.0f s)', tit_a{i}, xl_fin(1), xl_fin(2)), ...
            d2, ['mec_' nomi_a{i} '_zoom_finale'], xl_fin);
    end
end

% Errori diretti della meccanizzazione ideale (POS error, RPY exact error)
if has_id
    err_pos_id = pos_id - pos_true;
    err_vel_id = vel_id - vel_true;
    err_rpy_id = rad2deg(wrap_pi(rpy_id - rpy_true));

    for i = 1:3
        salva_singola(time, err_pos_id(:,i), sprintf('e_{p%s,id} [m]', assi_n{i}), ...
            sprintf('Errore Numerico Meccanizzazione Ideale - Posizione %s (POS error)', assi_n{i}), ...
            d2, ['mec_err_id_' nomi_p{i}]);

        salva_singola(time, err_vel_id(:,i), sprintf('e_{v%s,id} [m/s]', assi_n{i}), ...
            sprintf('Errore Numerico Meccanizzazione Ideale - Velocità %s', assi_n{i}), ...
            d2, ['mec_err_id_' nomi_v{i}]);

        salva_singola(time, err_rpy_id(:,i), sprintf('e_{%s,id} [deg]', nomi_a{i}), ...
            sprintf('Errore Numerico Meccanizzazione Ideale - %s (RPY exact error)', tit_a{i}), ...
            d2, ['mec_err_id_' nomi_a{i}]);
    end
end

%% ========================================================================
%  03. RISULTATI EKF (1 grafico = 1 file)
%  ========================================================================
d3 = fullfile(root_dir, '03_ekf_tracking');

% Traiettoria 2D NE: Ground Truth vs EKF vs Open-Loop (vista completa con deriva)
fig = nuova_fig([100, 100, 740, 560]);
plot(pos_true(:,2), pos_true(:,1), 'k-', 'LineWidth', 1.6); hold on; grid on; axis equal;
plot(X_hat(:,2), X_hat(:,1), 'b-', 'LineWidth', 1.3);
if has_ol, plot(pos_ol(:,2), pos_ol(:,1), 'r--', 'LineWidth', 1.1); end
plot(stazioni(:,2), stazioni(:,1), 'g^', 'MarkerSize', 9, 'MarkerFaceColor', 'g');
xlabel('Est p_E [m]'); ylabel('Nord p_N [m]');
title('Traiettoria Orizzontale NED: Ground Truth, EKF e Open-Loop');
if has_ol
    legend('Ground Truth', 'Stima EKF (12 stati)', 'Meccanizzazione Open-Loop', 'Stazioni BO', 'Location', 'best');
else
    legend('Ground Truth', 'Stima EKF (12 stati)', 'Stazioni BO', 'Location', 'best');
end
salva_fig(fig, d3, 'ekf_traiettoria_2d');

% Traiettoria 2D NE (Zoom su area Double-Grid e stazioni BO: True vs EKF)
fig = nuova_fig([100, 100, 740, 560]);
plot(pos_true(:,2), pos_true(:,1), 'k-', 'LineWidth', 1.8); hold on; grid on; axis equal;
plot(X_hat(:,2), X_hat(:,1), 'b--', 'LineWidth', 1.2);
plot(stazioni(:,2), stazioni(:,1), 'k^', 'MarkerSize', 9, 'MarkerFaceColor', 'y');
for i = 1:3
    text(stazioni(i,2)+8, stazioni(i,1)+8, sprintf('S_%d', i), 'FontWeight', 'bold');
end
xlabel('Est p_E [m]'); ylabel('Nord p_N [m]');
title('Traiettoria Orizzontale NED (Dettaglio Double-Grid): Ground Truth vs EKF');
legend('Ground Truth', 'Stima EKF (12 stati)', 'Stazioni BO', 'Location', 'best');
salva_fig(fig, d3, 'ekf_traiettoria_2d_zoom');

% Posizione EKF (su p_D sovrappone anche la misura del barometro) + Zoom
for i = 1:3
    % Vista completa (0-660 s)
    fig = nuova_fig();
    if i == 3 && ~isempty(t_baro)
        plot(t_baro, z_baro, '.', 'Color', [0.78 0.78 0.78], 'MarkerSize', 4); hold on;
    end
    plot(time, pos_true(:,i), 'k-', 'LineWidth', 1.5); hold on; grid on;
    plot(time, X_hat(:,i), 'b--', 'LineWidth', 1.2);
    xlabel('Tempo [s]'); ylabel('Posizione [m]');
    title(['Stima EKF: ' tit_p{i}]);
    if i == 3 && ~isempty(t_baro)
        legend('Misura Barometro', 'Ground Truth', 'Stima EKF', 'Location', 'best');
    else
        legend('Ground Truth', 'Stima EKF', 'Location', 'best');
    end
    salva_fig(fig, d3, ['ekf_' nomi_p{i}]);

    % Zoom posizione
    fig = nuova_fig();
    if i <= 2
        % p_N e p_E: 20 s attorno alla virata con errore EKF più visibile
        zc = find(vel_true(1:end-1, i) .* vel_true(2:end, i) <= 0 & ...
                  time(1:end-1) > 60 & time(1:end-1) < T_end - 30);
        if ~isempty(zc)
            [~, best_k] = max(abs(pos_true(zc, i) - X_hat(zc, i)));
            tc = time(zc(best_k));
        else
            tc = 150;
        end
        xl = [max(0, tc - 10), min(T_end, tc + 10)];
        idx = (time >= xl(1) & time <= xl(2));

        plot(time(idx), pos_true(idx, i), 'k-', 'LineWidth', 1.6); hold on; grid on;
        plot(time(idx), X_hat(idx, i), 'b--', 'LineWidth', 1.3);
        xlim(xl);
        y_all = [pos_true(idx, i); X_hat(idx, i)];
        pad = max(0.12 * (max(y_all) - min(y_all)), 0.2);
        ylim([min(y_all) - pad, max(y_all) + pad]);
        xlabel('Tempo [s]'); ylabel('Posizione [m]');
        title(sprintf('Stima EKF: %s (Zoom %.0f-%.0f s)', tit_p{i}, xl(1), xl(2)));
        legend('Ground Truth', 'Stima EKF', 'Location', 'best');
        fprintf('Zoom %s salvato su finestra [%.0f, %.0f] s\n', nomi_p{i}, xl(1), xl(2));
    else
        % p_D: zoom a quota costante con nuvola barometro a 20 Hz
        xl = xl_pD_zoom;
        idx = (time >= xl(1) & time <= xl(2));
        hold on; grid on;
        if ~isempty(t_baro)
            idx_b = (t_baro >= xl(1) & t_baro <= xl(2));
            plot(t_baro(idx_b), z_baro(idx_b), '.', 'Color', [0.68 0.68 0.68], 'MarkerSize', 7);
            y_all = [z_baro(idx_b); pos_true(idx, 3); X_hat(idx, 3)];
        else
            y_all = [pos_true(idx, 3); X_hat(idx, 3)];
        end
        plot(time(idx), pos_true(idx, 3), 'k-', 'LineWidth', 1.6);
        plot(time(idx), X_hat(idx, 3), 'b--', 'LineWidth', 1.3);
        xlim(xl);
        pad = max(0.12 * (max(y_all) - min(y_all)), 0.1);
        ylim([min(y_all) - pad, max(y_all) + pad]);
        xlabel('Tempo [s]'); ylabel('Posizione [m]');
        if ~isempty(t_baro)
            title(sprintf('Stima EKF %s vs Barometro (Zoom %.0f-%.0f s)', tit_p{3}, xl(1), xl(2)));
            legend('Misura Barometro (20 Hz)', 'Ground Truth', 'Stima EKF', 'Location', 'best');
        else
            title(sprintf('Stima EKF: %s (Zoom %.0f-%.0f s)', tit_p{3}, xl(1), xl(2)));
            legend('Ground Truth', 'Stima EKF', 'Location', 'best');
        end
        fprintf('Zoom pD salvato su finestra [%.0f, %.0f] s\n', xl(1), xl(2));
    end
    salva_fig(fig, d3, ['ekf_' nomi_p{i} '_zoom']);
end

% Velocità EKF (+ zoom transitorio iniziale)
for i = 1:3
    % Vista completa (0-660 s)
    fig = nuova_fig();
    plot(time, vel_true(:,i), 'k-', 'LineWidth', 1.5); hold on; grid on;
    plot(time, X_hat(:,i+3), 'b--', 'LineWidth', 1.2);
    xlabel('Tempo [s]'); ylabel('Velocità [m/s]');
    title(['Stima EKF: ' tit_v{i}]);
    legend('Ground Truth', 'Stima EKF', 'Location', 'best');
    salva_fig(fig, d3, ['ekf_' nomi_v{i}]);

    % Zoom velocità
    xl  = xl_vel_zoom;
    idx = (time >= xl(1) & time <= xl(2));
    fig = nuova_fig();
    plot(time(idx), vel_true(idx, i), 'k-', 'LineWidth', 1.6); hold on; grid on;
    plot(time(idx), X_hat(idx, i+3), 'b--', 'LineWidth', 1.3);
    xlim(xl);
    y_all = [vel_true(idx, i); X_hat(idx, i+3)];
    pad   = max(0.12 * (max(y_all) - min(y_all)), 0.05);
    ylim([min(y_all) - pad, max(y_all) + pad]);
    xlabel('Tempo [s]'); ylabel('Velocità [m/s]');
    title(sprintf('Stima EKF: %s (Zoom %.0f-%.0f s)', tit_v{i}, xl(1), xl(2)));
    legend('Ground Truth', 'Stima EKF', 'Location', 'best');
    salva_fig(fig, d3, ['ekf_' nomi_v{i} '_zoom']);
end

% Confronto completo a 3 curve: True vs EKF vs Open-Loop
if has_ol
    for i = 1:3
        fig = nuova_fig();
        plot(time, pos_true(:,i), 'k-', 'LineWidth', 1.6); hold on; grid on;
        plot(time, X_hat(:,i),    'b-', 'LineWidth', 1.3);
        plot(time, pos_ol(:,i),   'r--','LineWidth', 1.1);
        xlabel('Tempo [s]'); ylabel('Posizione [m]');
        title(['Confronto Completo (True vs EKF vs Open-Loop): ' tit_p{i}]);
        legend('Ground Truth', 'Stima EKF', 'Meccanizzazione Open-Loop', 'Location', 'best');
        salva_fig(fig, d3, ['ekf_vs_ol_' nomi_p{i}]);

        fig = nuova_fig();
        plot(time, vel_true(:,i), 'k-', 'LineWidth', 1.6); hold on; grid on;
        plot(time, X_hat(:,i+3),  'b-', 'LineWidth', 1.3);
        plot(time, vel_ol(:,i),   'r--','LineWidth', 1.1);
        xlabel('Tempo [s]'); ylabel('Velocità [m/s]');
        title(['Confronto Completo (True vs EKF vs Open-Loop): ' tit_v{i}]);
        legend('Ground Truth', 'Stima EKF', 'Meccanizzazione Open-Loop', 'Location', 'best');
        salva_fig(fig, d3, ['ekf_vs_ol_' nomi_v{i}]);
    end
end

% Assetto EKF: Ground Truth vs EKF vs Meccanizzazione (+ zoom)
for i = 1:3
    if i == 3
        yt = rad2deg(unwrap(rpy_true(:,i)));
        ye = yt + rad2deg(wrap_pi(X_hat(:,i+6) - rpy_true(:,i)));
        yo = [];
        if has_ol, yo = yt + rad2deg(wrap_pi(rpy_ol(:,i) - rpy_true(:,i))); end
    else
        yt = rad2deg(wrap_pi(rpy_true(:,i)));
        ye = rad2deg(wrap_pi(X_hat(:,i+6)));
        yo = [];
        if has_ol, yo = rad2deg(wrap_pi(rpy_ol(:,i))); end
    end

    for z = 1:2
        fig = nuova_fig();
        plot(time, yt, 'k-', 'LineWidth', 1.5); hold on; grid on;
        plot(time, ye, 'b-', 'LineWidth', 1.2);
        if ~isempty(yo)
            plot(time, yo, 'r--', 'LineWidth', 1.0);
            legend('Ground Truth', 'Stima EKF', 'Meccanizzazione Open-Loop', 'Location', 'best');
        else
            legend('Ground Truth', 'Stima EKF', 'Location', 'best');
        end
        xlabel('Tempo [s]'); ylabel('Angolo [deg]');
        if z == 1
            title(['Stima EKF vs Open-Loop: ' tit_a{i}]);
            salva_fig(fig, d3, ['ekf_' nomi_a{i}]);
        else
            if i == 3
                xl_a = xl_psi_zoom;
            else
                xl_a = xl_att_zoom;
            end
            xlim(xl_a);
            idx_z = (time >= xl_a(1) & time <= xl_a(2));
            y_vis = [yt(idx_z); ye(idx_z)];
            if ~isempty(yo), y_vis = [y_vis; yo(idx_z)]; end
            ymin = min(y_vis); ymax = max(y_vis);
            pad  = max(0.08 * (ymax - ymin), 1e-3);
            ylim([ymin - pad, ymax + pad]);
            title(sprintf('Stima EKF vs Open-Loop: %s (Zoom %.0f-%.0f s)', ...
                tit_a{i}, xl_a(1), xl_a(2)));
            salva_fig(fig, d3, ['ekf_' nomi_a{i} '_zoom']);
        end
    end
end

% Bias accelerometri EKF
nomi_b = {'bax', 'bay', 'baz'};
tit_b  = {'Bias Accelerometro x (b_{ax})', 'Bias Accelerometro y (b_{ay})', 'Bias Accelerometro z (b_{az})'};
for i = 1:3
    fig = nuova_fig();
    yline(b_a_true(i), 'k-', 'LineWidth', 1.5); hold on; grid on;
    plot(time, X_hat(:,i+9), 'b-', 'LineWidth', 1.3);
    xlabel('Tempo [s]'); ylabel('Bias [m/s^2]');
    title(['Stima EKF: ' tit_b{i}]);
    legend('Valore Vero', 'Stima EKF', 'Location', 'best');
    salva_fig(fig, d3, ['ekf_' nomi_b{i}]);
end

%% ========================================================================
%  04. CONSISTENZA STATISTICA +/- 3*SIGMA (12 grafici separati)
%  ========================================================================
if ~isempty(P_out)
    d4 = fullfile(root_dir, '04_consistenza_3sigma');
    P_num   = estrai_cov(P_out, 12, N);
    X_true  = [pos_true, vel_true, rpy_true, repmat(b_a_true(:).', N, 1)];
    err_ekf = X_true - X_hat;
    err_ekf(:, 7:9) = wrap_pi(err_ekf(:, 7:9));

    sigma_ekf = zeros(N, 12);
    for k = 1:N
        sigma_ekf(k, :) = sqrt(max(diag(P_num(:, :, k)), 0)).';
    end
    banda_3s = 3 * sigma_ekf;

    nomi_err = {'pN','pE','pD','vN','vE','vD','phi','theta','psi','bax','bay','baz'};
    lbl_err  = {'e_{pN} [m]','e_{pE} [m]','e_{pD} [m]', ...
                'e_{vN} [m/s]','e_{vE} [m/s]','e_{vD} [m/s]', ...
                'e_{\phi} [deg]','e_{\theta} [deg]','e_{\psi} [deg]', ...
                'e_{bax} [m/s^2]','e_{bay} [m/s^2]','e_{baz} [m/s^2]'};
    tit_err  = {'Errore Posizione Nord (p_N)','Errore Posizione Est (p_E)','Errore Posizione Down (p_D)', ...
                'Errore Velocità Nord (v_N)','Errore Velocità Est (v_E)','Errore Velocità Down (v_D)', ...
                'Errore Rollio (\phi)','Errore Beccheggio (\theta)','Errore Imbardata (\psi)', ...
                'Errore Bias b_{ax}','Errore Bias b_{ay}','Errore Bias b_{az}'};

    for i = 1:12
        scala = 1;
        if i >= 7 && i <= 9, scala = 180/pi; end
        fig = nuova_fig();
        plot(time, err_ekf(:,i)*scala, 'b-', 'LineWidth', 1.1); hold on; grid on;
        plot(time,  banda_3s(:,i)*scala, 'r--', 'LineWidth', 1.1);
        plot(time, -banda_3s(:,i)*scala, 'r--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
        xlim([0, T_end]);
        if i == 7
            ylim(yl_err3s_phi);
        elseif i == 9
            ylim(yl_err3s_psi);
        end
        xlabel('Tempo [s]'); ylabel(lbl_err{i});
        title([tit_err{i} ' e Bande \pm3\sigma']);
        legend('Errore EKF', '\pm3\sigma', 'Location', 'best');
        salva_fig(fig, d4, ['err3s_' nomi_err{i}]);
    end
end

%% ========================================================================
%  05. MISURE GREZZE SENSORI (1 grafico = 1 file)
%  ========================================================================
d5   = fullfile(root_dir, '05_sensori_grezzi');
assi = {'x', 'y', 'z'};

% Accelerometro (200 Hz)
[t_acc, acc_d] = estrai_rate_base(Acc_meas, time, N, 'f_b_meas');
if ~isempty(acc_d)
    for i = 1:3
        salva_singola(t_acc, acc_d(:,i), sprintf('f_%s^b [m/s^2]', assi{i}), ...
            sprintf('Misura Accelerometro BMI088 - Asse %s (200 Hz)', assi{i}), d5, ['sens_acc_' assi{i}]);
    end
end

% Giroscopio (200 Hz)
[t_gyr, gyr_d] = estrai_rate_base(Omega_meas, time, N, 'w_b_meas');
if ~isempty(gyr_d)
    nomi_g = {'p', 'q', 'r'};
    for i = 1:3
        salva_singola(t_gyr, gyr_d(:,i), sprintf('%s [rad/s]', nomi_g{i}), ...
            sprintf('Misura Giroscopio BMI088 - Asse %s (200 Hz)', assi{i}), d5, ['sens_gyro_' assi{i}]);
    end
end

% Magnetometro (100 Hz)
[t_mag, mag_d] = estrai_multirate(mag_meas, time, N, 3, 'm_b_meas', 'time_mag');
if ~isempty(mag_d)
    for i = 1:3
        salva_singola(t_mag, mag_d(:,i), sprintf('m_%s^b [\\muT]', assi{i}), ...
            sprintf('Misura Magnetometro LIS3MDL - Asse %s (100 Hz)', assi{i}), d5, ['sens_mag_' assi{i}]);
    end
end

% Barometro (20 Hz)
if ~isempty(t_baro)
    salva_singola(t_baro, z_baro, 'p_D [m]', ...
        'Misura Altimetro Barometrico BMP388 (20 Hz)', d5, 'sens_baro_pD');
end

% Bearing-Only 3 Stazioni (5 Hz)
[t_bo, bo_d] = estrai_multirate(BO_meas, time, N, 3, 'alpha_bo_meas', 'time_bo');
if ~isempty(bo_d)
    for s = 1:3
        salva_singola(t_bo, rad2deg(bo_d(:,s)), sprintf('\\alpha_%d [deg]', s), ...
            sprintf('Misura Bearing-Only Stazione %d [%d, %d] m (5 Hz)', s, stazioni(s,1), stazioni(s,2)), ...
            d5, sprintf('sens_bo_staz%d', s));
    end
end

fprintf('Esportazione completata! Tutti i grafici singoli sono in "%s/".\n', root_dir);

%% ========================================================================
%  FUNZIONI DI SUPPORTO (devono restare in fondo allo script)
%  ========================================================================
function val = trova_segnale(out_obj, candidati)
    val = [];
    for k = 1:numel(candidati)
        nome = candidati{k};
        if ~isempty(out_obj) && isprop(out_obj, nome)
            val = out_obj.(nome);
            return;
        elseif evalin('base', sprintf('exist(''%s'', ''var'')', nome))
            val = evalin('base', nome);
            return;
        end
    end
end

function s = stato_str(flag)
    if flag, s = 'OK'; else, s = 'NON TROVATO'; end
end

function fig = nuova_fig(pos)
    if nargin < 1, pos = [100, 100, 740, 440]; end
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', pos);
    try theme(fig, 'light'); catch, end
end

function salva_fig(fig, cartella, nome_base)
    exportgraphics(fig, fullfile(cartella, [nome_base, '.pdf']), 'ContentType', 'vector');
    exportgraphics(fig, fullfile(cartella, [nome_base, '.png']), 'Resolution', 300);
    close(fig);
end

function salva_singola(t, y, ylab, titolo, cartella, nome_base)
    fig = nuova_fig();
    plot(t, y, 'b-', 'LineWidth', 1.2); grid on;
    xlabel('Tempo [s]'); ylabel(ylab); title(titolo);
    salva_fig(fig, cartella, nome_base);
end

function col = cond_col(flag, mat, idx)
    if flag, col = mat(:, idx); else, col = []; end
end

function plot_mecc(t, y_true, y_ol, y_id, ylab, titolo, cartella, nome_base, xl)
fig = nuova_fig();
plot(t, y_true, 'k-', 'LineWidth', 1.6); hold on; grid on;
plot(t, y_ol, 'r--', 'LineWidth', 1.2);
if ~isempty(y_id)
    plot(t, y_id, 'g:', 'LineWidth', 1.6);
    legend('Ground Truth', 'Meccanizzazione Reale', 'Meccanizzazione Ideale', 'Location', 'best');
else
    legend('Ground Truth', 'Meccanizzazione Reale', 'Location', 'best');
end
if ~isempty(xl)
    xlim(xl);
    idx = (t >= xl(1) & t <= xl(2));
    y_vis = [y_true(idx); y_ol(idx)];
    if ~isempty(y_id), y_vis = [y_vis; y_id(idx)]; end
    ymin = min(y_vis); ymax = max(y_vis);
    pad  = max(0.08 * (ymax - ymin), 1e-6);
    ylim([ymin - pad, ymax + pad]);
end
xlabel('Tempo [s]'); ylabel(ylab); title(titolo);
salva_fig(fig, cartella, nome_base);
end

function plot_mecc_id_zoom(t, y_true, y_id, ylab, titolo, cartella, nome_base, xl)
idx = (t >= xl(1) & t <= xl(2));

fig = nuova_fig();
plot(t(idx), y_true(idx), 'k-', 'LineWidth', 1.6); hold on; grid on;
plot(t(idx), y_id(idx), 'g--', 'LineWidth', 1.5);
xlim(xl);
ymin = min([y_true(idx); y_id(idx)]);
ymax = max([y_true(idx); y_id(idx)]);
pad  = max(0.15 * (ymax - ymin), 1e-16);
ylim([ymin - pad, ymax + pad]);

xlabel('Tempo [s]');
ylabel(ylab);
tit_base = regexprep(titolo, '\s*\(Zoom.*$', '');
title(sprintf('%s (Zoom %.2f-%.2f s)', tit_base, xl(1), xl(2)));
legend('Ground Truth', 'Meccanizzazione Ideale', 'Location', 'best');
salva_fig(fig, cartella, nome_base);
end
function [t_out, y_out] = estrai_rate_base(sig_sim, time, N, fallback_var)
    if ~isempty(sig_sim)
        t_out = time;
        y_out = estrai_serie(sig_sim, N);
        y_out = y_out(:, 1:min(3, size(y_out, 2)));
    elseif evalin('base', sprintf('exist(''%s'', ''var'')', fallback_var))
        t_out = time;
        y_out = evalin('base', fallback_var);
    else
        t_out = []; y_out = [];
    end
end

function [t_out, y_out] = estrai_multirate(sig_sim, time, N, n_data_cols, fb_data, fb_time)
    if ~isempty(sig_sim)
        raw = estrai_serie(sig_sim, N);
        if size(raw, 2) > n_data_cols
            % Ultima colonna = timestamp del Digital Clock: estrae i soli istanti di aggiornamento
            t_col = raw(:, n_data_cols + 1);
            [~, idx] = unique(round(t_col, 4), 'first');
            t_out = t_col(idx);
            y_out = raw(idx, 1:n_data_cols);
        else
            t_out = time;
            y_out = raw(:, 1:min(n_data_cols, size(raw, 2)));
        end
    elseif evalin('base', sprintf('exist(''%s'', ''var'') && exist(''%s'', ''var'')', fb_data, fb_time))
        t_out = evalin('base', fb_time);
        t_out = t_out(:);
        y_out = evalin('base', fb_data);
    else
        t_out = []; y_out = [];
    end
end

function d = estrai_serie(v, N)
    if isa(v, 'timeseries')
        d = v.Data;
    elseif isstruct(v) && isfield(v, 'signals')
        d = v.signals.values;
    else
        d = v;
    end
    d = squeeze(d);
    if size(d, 2) == N && size(d, 1) ~= N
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