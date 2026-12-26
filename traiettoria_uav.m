clear; clc; close all;

%% 1. Parametri temporali e scenario Quadricottero (Double-Grid Terrain-Following R = 25 m)
fs_imu = 200;               % Frequenza IMU [Hz]
ST     = 1 / fs_imu;        % Passo di campionamento [s] (0.005 s)
g      = 9.80665;           % Gravità standard NED [m/s^2]
g_n    = [0; 0; g];

% Coordinate NED delle 3 stazioni fisse a terra [m] (triangolo equilatero centrato in [200, -20])
stazioni = [ 340,  -20,  -8;
             130, -141, -15;
             130,  101, -10 ];

% Modello del terreno (versante collinare: +6% verso Est, +4% verso Nord)
h_ground_fn = @(N, E) 0.04 * (N - 200) + 0.06 * (E + 20);

%% 2. Costruzione Doppia Griglia 100x100 m con virate larghe (R = 25 m)
% Area monitorata a terra: N in [150, 250] m, E in [-70, +30] m
R       = 25;               % Raggio di virata largo [m] (passo strisciate = 50 m)
ds_arc3 = R * (pi / 6);     % Lunghezza d'arco esatta di 30 deg (~13.09 m)

% --- 0. Arco di immissione iniziale 90 deg a quota 55 m AGL (Nord -> Est) ---
a0    = deg2rad(0:30:90).';
XY_wp = [125 + R*sin(a0), -70 - R*cos(a0)];
T_wp  = [cos(a0),          sin(a0)];
ds_wp = repmat(ds_arc3, length(a0) - 1, 1);

% --- PASSATA 1 (Quota alta 55 m AGL costante, 3 strisciate Est-Ovest) ---
% 1. Strisciata EW 1 (verso Est, N = 150, E: -70 -> +30)
XY_wp = [XY_wp; 150, -50; 150, -30; 150, -10; 150, 10; 150, 30];
T_wp  = [T_wp;    0,   1;   0,   1;   0,   1;   0,  1;   0,  1];
ds_wp = [ds_wp; 20; 20; 20; 20; 20];

% 2. U-turn 1 (semicerchio largo a Est, R = 25 m)
a = deg2rad(-60:30:90).';
XY_wp = [XY_wp; 175 + R*sin(a), 30 + R*cos(a)];
T_wp  = [T_wp;  cos(a),        -sin(a)];
ds_wp = [ds_wp; repmat(ds_arc3, length(a), 1)];

% 3. Strisciata EW 2 (verso Ovest, N = 200, E: +30 -> -70)
XY_wp = [XY_wp; 200, 10; 200, -10; 200, -30; 200, -50; 200, -70];
T_wp  = [T_wp;    0, -1;   0,  -1;   0,  -1;   0,  -1;   0,  -1];
ds_wp = [ds_wp; 20; 20; 20; 20; 20];

% 4. U-turn 2 (semicerchio largo a Ovest, R = 25 m)
a = deg2rad(-60:30:90).';
XY_wp = [XY_wp; 225 + R*sin(a), -70 - R*cos(a)];
T_wp  = [T_wp;  cos(a),          sin(a)];
ds_wp = [ds_wp; repmat(ds_arc3, length(a), 1)];

% 5. Strisciata EW 3 (verso Est, N = 250, E: -70 -> +30)
XY_wp = [XY_wp; 250, -50; 250, -30; 250, -10; 250, 10; 250, 30];
T_wp  = [T_wp;    0,   1;   0,   1;   0,   1;   0,  1;   0,  1];
ds_wp = [ds_wp; 20; 20; 20; 20; 20];
idx_desc_start = size(XY_wp, 1);  % Inizio discesa intermedia 55 -> 30 m AGL

% --- RACCORDO ELICOIDALE DISCENDENTE 270 deg (angolo NE, R = 25 m) ---
XY_wp = [XY_wp; 250, 55];
T_wp  = [T_wp;    0,  1];
ds_wp = [ds_wp; 25];

a = deg2rad(-60:30:180).';
XY_wp = [XY_wp; 275 + R*sin(a), 55 + R*cos(a)];
T_wp  = [T_wp;  cos(a),        -sin(a)];
ds_wp = [ds_wp; repmat(ds_arc3, length(a), 1)];

XY_wp = [XY_wp; 250, 30];
T_wp  = [T_wp;   -1,  0];
ds_wp = [ds_wp; 25];
idx_desc_end = size(XY_wp, 1);    % Fine discesa (arrivo a 30 m AGL)

% --- PASSATA 2 (Quota bassa 30 m AGL costante, 3 strisciate Nord-Sud ortogonali) ---
% 6. Strisciata NS 1 (verso Sud, E = +30, N: 250 -> 150)
XY_wp = [XY_wp; 230, 30; 210, 30; 190, 30; 170, 30; 150, 30];
T_wp  = [T_wp;   -1,  0;  -1,  0;  -1,  0;  -1,  0;  -1,  0];
ds_wp = [ds_wp; 20; 20; 20; 20; 20];

% 7. U-turn 3 (semicerchio largo a Sud, R = 25 m)
a = deg2rad(30:30:180).';
XY_wp = [XY_wp; 150 - R*sin(a), 5 + R*cos(a)];
T_wp  = [T_wp; -cos(a),       -sin(a)];
ds_wp = [ds_wp; repmat(ds_arc3, length(a), 1)];

% 8. Strisciata NS 2 (verso Nord, E = -20, N: 150 -> 250)
XY_wp = [XY_wp; 170, -20; 190, -20; 210, -20; 230, -20; 250, -20];
T_wp  = [T_wp;    1,   0;   1,   0;   1,   0;   1,   0;   1,   0];
ds_wp = [ds_wp; 20; 20; 20; 20; 20];

% 9. U-turn 4 (semicerchio largo a Nord, R = 25 m)
a = deg2rad(30:30:180).';
XY_wp = [XY_wp; 250 + R*sin(a), -45 + R*cos(a)];
T_wp  = [T_wp;  cos(a),        -sin(a)];
ds_wp = [ds_wp; repmat(ds_arc3, length(a), 1)];

% 10. Strisciata NS 3 (verso Sud, E = -70, N: 250 -> 150)
XY_wp = [XY_wp; 230, -70; 210, -70; 190, -70; 170, -70; 150, -70];
T_wp  = [T_wp;   -1,   0;  -1,   0;  -1,   0;  -1,   0;  -1,   0];
ds_wp = [ds_wp; 20; 20; 20; 20; 20];

assert(length(ds_wp) == size(XY_wp, 1) - 1, 'Errore lunghezza ds_wp!');

% Parametrizzazione temporale: velocità di crociera dolce (~1.66 m/s) + rampe avvio/arresto
T_tot        = 660; % Durata missione: 11 minuti (132000 campioni @ 200 Hz)
cum_s        = [0; cumsum(ds_wp)];
ds_time      = ds_wp;
ds_time(1)   = 2.5 * ds_time(1);
ds_time(end) = 2.5 * ds_time(end);
time_wp      = ([0; cumsum(ds_time)] / sum(ds_time)) * T_tot;

% Altezza sopra il suolo (55 m AGL -> elica -> 30 m AGL) + Quota assoluta NED
n_wp  = size(XY_wp, 1);
h_agl = zeros(n_wp, 1);
h_gnd = h_ground_fn(XY_wp(:,1), XY_wp(:,2));

s1    = cum_s(idx_desc_start);
s2    = cum_s(idx_desc_end);
L_dsc = s2 - s1;

for k = 1:n_wp
    s_k = cum_s(k);
    if s_k <= s1
        h_agl(k) = 55;
    elseif s_k <= s2
        u = (s_k - s1) / L_dsc;
        h_agl(k) = 55 - 25 * 0.5 * (1 - cos(pi * u));
    else
        h_agl(k) = 30;
    end
end

Z_wp = -(h_gnd + h_agl); % Coordinata Down in NED [m]

% Profilo di prua (yaw) tangente al percorso 2D; roll e pitch verranno
% ricavati fisicamente dall'accelerazione del quadricottero nella Sezione 5
yaw_deg   = rad2deg(unwrap(atan2(T_wp(:,2), T_wp(:,1))));
pitch_deg = zeros(n_wp, 1);
roll_deg  = zeros(n_wp, 1);

constraints = [time_wp, XY_wp, Z_wp, yaw_deg, pitch_deg, roll_deg];

%% 3. Generazione traiettoria spline naturale C^2 tramite waypointTrajectory
traj = waypointTrajectory(constraints(:, 2:4), constraints(:, 1), ...
    'Orientation', quaternion(constraints(:, 5:7), 'eulerd', 'ZYX', 'frame'), ...
    'SampleRate',  1/ST);

N_max   = round(constraints(end, 1) / ST) + 1;
pos     = zeros(N_max, 3);
vel_n   = zeros(N_max, 3);
acc_n   = zeros(N_max, 3);
omega_n = zeros(N_max, 3);
q_in    = quaternion.zeros(N_max, 1);

idx = 1;
while ~isDone(traj)
    [pos(idx,:), q_in(idx), vel_n(idx,:), acc_n(idx,:), omega_n(idx,:)] = traj();
    idx = idx + 1;
end

N       = idx - 1;
pos     = pos(1:N, :);
vel_n   = vel_n(1:N, :);
acc_n   = acc_n(1:N, :);
omega_n = omega_n(1:N, :);
q_in    = q_in(1:N);
time    = (0:N-1).' * ST;

%% 4. Filtro passa-basso del 2° ordine a fase zero e re-integrazione cinematica
lp_tc = 2.0;
if exist('tf', 'file')
    G_lp = tf(1, conv([1/lp_tc 1], [1/lp_tc 1]));
    G_d  = c2d(G_lp, ST);
    [b_lp, a_lp] = tfdata(G_d, 'v');
else
    tau   = 1 / lp_tc;
    p_z   = exp(-ST / tau);
    alpha = ST / tau;
    b_lp  = [0, 1 - p_z*(1 + alpha), p_z*(p_z - 1 + alpha)];
    a_lp  = [1, -2*p_z, p_z^2];
end

if exist('filtfilt', 'file')
    acc_n_f = filtfilt(b_lp, a_lp, acc_n);
else
    acc_tmp = filter(b_lp, a_lp, acc_n);
    acc_n_f = flipud(filter(b_lp, a_lp, flipud(acc_tmp)));
end

vel_n_f = vel_n(1, :) + cumtrapz(time, acc_n_f);
pos_f   = pos(1, :)   + cumtrapz(time, vel_n_f);

%% 5. Dinamica di assetto esatta del quadricottero (spinta pura, drag trascurabile)
% Estrazione della prua liscia psi(t) dal quaternione di waypointTrajectory
psi_raw = zeros(N, 1);
for k = 1:N
    rm_yaw     = rotmat(q_in(k), 'frame');    % Rotazione pura attorno a Z
    eul_yaw    = rotm2eul(rm_yaw.', 'ZYX');
    psi_raw(k) = eul_yaw(1);
end
psi_unw = unwrap(psi_raw);
psi     = mod(psi_unw + pi, 2*pi) - pi;       % In [-pi, pi]

% Dinamica traslazionale del quadricottero con rotor drag lineare:
%   m * a_n = m * g_n + C_b^n * [0; 0; -T] - m * k_d * v_n
%   => C_b^n * [0; 0; -T/m] = (a_n + k_d * v_n) - g_n
k_d    = 0.28;                      % Coefficiente di rotor drag lineare [1/s]
a_req  = acc_n_f + k_d * vel_n_f;   % Accelerazione richiesta alla sola spinta [m/s^2]

aN_req = a_req(:, 1);
aE_req = a_req(:, 2);
aD_req = a_req(:, 3);

% Proiezione in terna orizzontale ruotata di psi (heading frame)
ax_h   =  aN_req .* cos(psi_unw) + aE_req .* sin(psi_unw);
ay_h   = -aN_req .* sin(psi_unw) + aE_req .* cos(psi_unw);
az_eff = g - aD_req;

% Rollio e beccheggio esatti per orientare la spinta lungo -z_b
theta  = atan2(-ax_h, az_eff);
phi    = atan2( ay_h, hypot(ax_h, az_eff));
rpy    = [phi, theta, psi];

% Derivate temporali degli angoli di Eulero e velocità angolari body pqr = T_Theta^{-1} * Theta_dot
phi_dot   = gradient(phi,     ST);
theta_dot = gradient(theta,   ST);
psi_dot   = gradient(psi_unw, ST);

pqr    = zeros(N, 3);
rm_all = zeros(3, 3, N);

for k = 1:N
    ph = phi(k); th = theta(k); ps = psi(k);
    cph = cos(ph); sph = sin(ph);
    cth = cos(th); sth = sin(th);
    cps = cos(ps); sps = sin(ps);

    % Velocità angolari body esatte dalla cinematica inversa ZYX
    pqr(k, 1) = phi_dot(k) - psi_dot(k) * sth;
    pqr(k, 2) = theta_dot(k) * cph + psi_dot(k) * sph * cth;
    pqr(k, 3) = -theta_dot(k) * sph + psi_dot(k) * cph * cth;

    % Matrice di rotazione C_n^b = Rx(phi)' * Ry(theta)' * Rz(psi)'
    Rx_T = [1,   0,   0;
            0, cph, sph;
            0,-sph, cph];
    Ry_T = [cth, 0,-sth;
              0, 1,   0;
            sth, 0, cth];
    Rz_T = [ cps, sps, 0;
            -sps, cps, 0;
               0,   0, 1];
    rm_all(:, :, k) = Rx_T * Ry_T * Rz_T;
end

%% 6. Verifiche di coerenza cinematica, assetto e fisica del quadricottero
err_pos  = max(vecnorm(pos_f - (pos_f(1,:) + cumtrapz(time, vel_n_f)), 2, 2));
err_vel  = max(vecnorm(vel_n_f - (vel_n_f(1,:) + cumtrapz(time, acc_n_f)), 2, 2));
scarto_f = max(vecnorm(pos_f - pos, 2, 2));
vh       = hypot(vel_n_f(:,1), vel_n_f(:,2));
a_hor    = hypot(acc_n_f(:,1), acc_n_f(:,2));
a_tot    = vecnorm(acc_n_f, 2, 2);

% Controllo coerenza rpy vs pqr (integrazione trapezoidale come in Passo 5)
theta_dot_chk = zeros(N, 3);
f_b_chk       = zeros(N, 3);
for k = 1:N
    ph = phi(k); th = theta(k);
    T_th = [1, sin(ph)*tan(th),  cos(ph)*tan(th);
            0, cos(ph),         -sin(ph);
            0, sin(ph)/cos(th),  cos(ph)/cos(th)];
    theta_dot_chk(k, :) = (T_th * pqr(k, :).').';
    % Verifica spinta pura lungo -z_b (al netto del drag aerodinamico)
    f_b_chk(k, :) = (rm_all(:, :, k) * (a_req(k, :).' - g_n)).';
end
rpy_int     = [phi(1), theta(1), psi_unw(1)] + cumtrapz(time, theta_dot_chk);
err_rpy_deg = max(max(abs(rad2deg(rpy_int - [phi, theta, psi_unw]))));
max_fb_xy   = max(hypot(f_b_chk(:,1), f_b_chk(:,2)));

fprintf('--- VERIFICA DOUBLE-GRID QUADRICOTTERO ESATTO (R = 25 m) ---\n');
fprintf('Campioni generati          : %d (durata %.2f s)\n', N, time(end));
fprintf('Lunghezza percorso         : %.1f m\n', cum_s(end));
fprintf('Scarto max pos_f vs pos    : %.3f m\n', scarto_f);
fprintf('Errore coerenza pos vs vel : %.2e m\n', err_pos);
fprintf('Errore coerenza vel vs acc : %.2e m/s\n', err_vel);
fprintf('Errore coerenza rpy vs pqr : %.2e deg\n', err_rpy_deg);
fprintf('Max |f_b,xy| (spinta pura) : %.2e m/s^2\n', max_fb_xy);
fprintf('Range velocità orizzontale : [%.2f, %.2f] m/s\n', min(vh), max(vh));
fprintf('Max accelerazione orizz.   : %.4f m/s^2 (totale max: %.4f m/s^2)\n', max(a_hor), max(a_tot));
fprintf('Quota assoluta (-pD)       : [%.2f, %.2f] m\n', min(-pos_f(:,3)), max(-pos_f(:,3)));
fprintf('Range pitch (theta)        : [%.2f, %.2f] deg\n', min(rad2deg(rpy(:,2))), max(rad2deg(rpy(:,2))));
fprintf('Range roll (phi)           : [%.2f, %.2f] deg\n', min(rad2deg(rpy(:,1))), max(rad2deg(rpy(:,1))));

%% 7. Grafici di verifica (3D e Assetto Quadricottero)
area_E = [-70, 30, 30, -70, -70];
area_N = [150, 150, 250, 250, 150];
area_Z = h_ground_fn(area_N, area_E);

fig3d = figure('Name', 'Traiettoria 3D Quadricottero Double-Grid Terrain-Following', ...
    'Color', 'w', 'Position', [100, 100, 820, 560]);
try
    theme(fig3d, 'light');   % Forza il tema chiaro su MATLAB R2024b/R2025a+
catch
end

% Versante opaco chiaro (niente FaceAlpha -> PDF vettoriale istantaneo)
patch(area_E, area_N, area_Z, [0.91 0.96 0.91], ...
    'EdgeColor', [0.2 0.55 0.2], 'LineWidth', 1.5);
hold on; grid on;

idx_p = 1:20:size(pos_f, 1);  % Sottocampionamento solo per il grafico (10 Hz)
plot3(pos_f(idx_p,2), pos_f(idx_p,1), -pos_f(idx_p,3), 'b-', 'LineWidth', 1.8);
plot3(pos_f(1,2), pos_f(1,1), -pos_f(1,3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
plot3(pos_f(end,2), pos_f(end,1), -pos_f(end,3), 'rs', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
plot3(stazioni(:,2), stazioni(:,1), -stazioni(:,3), 'k^', 'MarkerSize', 9, 'MarkerFaceColor', 'y');
for i = 1:3
    text(stazioni(i,2)+10, stazioni(i,1)+10, -stazioni(i,3)+3, ...
        sprintf('Staz. %d', i), 'FontWeight', 'bold', 'Color', 'k');
end

ax = gca;
set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'ZColor', 'k', ...
    'GridColor', [0.75 0.75 0.75], 'GridAlpha', 0.6);
xlabel('East p_E [m]', 'Color', 'k');
ylabel('North p_N [m]', 'Color', 'k');
zlabel('Quota (-p_D) [m]', 'Color', 'k');
title('Double-Grid Terrain-Following Quadricottero (55 \rightarrow 30 m AGL, R = 25 m)', 'Color', 'k');

lgd = legend('Versante monitorato (100\times100 m)', 'Traiettoria Quadricottero', ...
    'Start (55 m AGL)', 'End (30 m AGL)', 'Stazioni BO', 'Location', 'best');
set(lgd, 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.6 0.6 0.6]);
zlim([-10 70]); view(38, 28);

% Esporta direttamente nella cartella della relazione (sfondo bianco garantito)
if ~exist('figure_relazione/01_traiettoria', 'dir')
    mkdir('figure_relazione/01_traiettoria');
end
drawnow;
exportgraphics(fig3d, 'figure_relazione/01_traiettoria/traj_3d_uav.pdf', ...
    'ContentType', 'vector', 'BackgroundColor', 'white');
exportgraphics(fig3d, 'figure_relazione/01_traiettoria/traj_3d_uav.png', ...
    'Resolution', 300, 'BackgroundColor', 'white');
save('ground_truth_uav.mat', 'time', 'ST', 'fs_imu', 'g', 'g_n', 'stazioni', ...
    'pos_f', 'vel_n_f', 'acc_n', 'acc_n_f', 'rpy', 'pqr', 'rm_all');