clear; clc;

%% 1. Variabili simboliche (12 stati)
syms pN pE pD vN vE vD phi theta psi bax bay baz real
syms fx fy fz p q r real
syms g mN mE mD real
syms S1N S1E S2N S2E S3N S3E real

X = [pN; pE; pD; vN; vE; vD; phi; theta; psi; bax; bay; baz];

%% 2. Matrici di rotazione SNAME ZYX e cinematica di Eulero
c_phi = cos(phi); s_phi = sin(phi);
c_th  = cos(theta); s_th = sin(theta);
c_psi = cos(psi); s_psi = sin(psi);

Cn2b = [ c_th*c_psi,                          c_th*s_psi,                         -s_th;
    s_phi*s_th*c_psi - c_phi*s_psi,      s_phi*s_th*s_psi + c_phi*c_psi,      s_phi*c_th;
    c_phi*s_th*c_psi + s_phi*s_psi,      c_phi*s_th*s_psi - s_phi*c_psi,      c_phi*c_th ];
Cb2n = Cn2b.';

J_eul = [ 1,  s_phi*s_th/c_th,  c_phi*s_th/c_th;
    0,  c_phi,           -s_phi;
    0,  s_phi/c_th,       c_phi/c_th ];

%% 3. Dinamica non lineare f(x, u) e Jacobiano A
f_vera  = [fx; fy; fz] - [bax; bay; baz];
p_dot   = [vN; vE; vD];
v_dot   = Cb2n * f_vera + [0; 0; g];
att_dot = J_eul * [p; q; r];
ba_dot  = [0; 0; 0];

f_sys = [p_dot; v_dot; att_dot; ba_dot];
A_sym = jacobian(f_sys, X);

%% 4. Equazioni di misura e Jacobiani H
h_acc = Cn2b * [0; 0; -g] + [bax; bay; baz];
h_mag = Cn2b * [mN; mE; mD];
h_dam = [h_acc; h_mag];

h_bo  = [ atan2(S1E - pE, S1N - pN);
    atan2(S2E - pE, S2N - pN);
    atan2(S3E - pE, S3N - pN) ];

h_alt = pD;

H_dam_sym = jacobian(h_dam, X);
H_bo_sym  = jacobian(h_bo, X);
H_alt_sym = jacobian(h_alt, X);

%% 5. Valutazione numerica in manovra dinamica (scenario UAV)
stati_val    = [195, -20, -45, 1.2, 0.8, -0.3, 0.08, -0.05, 0.6, 0.035, -0.045, 0.025];
ingressi_val = [0.2, -0.3, -9.78, 0.02, -0.01, 0.05];
cost_val     = [9.80665, 23.2, 1.4, 40.3];
stazioni_val = [340, -20, 130, -141, 130, 101];

A_num     = double(subs(A_sym, [X.', fx, fy, fz, p, q, r, g, mN, mE, mD], [stati_val, ingressi_val, cost_val]));
H_dam_num = double(subs(H_dam_sym, [X.', g, mN, mE, mD], [stati_val, cost_val]));
H_bo_num  = double(subs(H_bo_sym, [X.', S1N, S1E, S2N, S2E, S3N, S3E], [stati_val, stazioni_val]));
H_alt_num = double(subs(H_alt_sym, X.', stati_val));

% Caso 1: Senza barometro (9 misure)
H1 = [H_dam_num; H_bo_num];
O1 = zeros(9*12, 12);
for i = 1:12
    O1(9*(i-1)+1 : 9*i, :) = H1 * (A_num^(i-1));
end
fprintf('Caso 1 (senza barometro) -> Rango O: %d / 12\n', rank(O1));

% Caso 2: Con barometro (10 misure)
H2 = [H_dam_num; H_bo_num; H_alt_num];
O2 = zeros(10*12, 12);
for i = 1:12
    O2(10*(i-1)+1 : 10*i, :) = H2 * (A_num^(i-1));
end
fprintf('Caso 2 (con barometro)   -> Rango O: %d / 12\n', rank(O2));

%% 6. Verifica numerica degli Jacobiani analitici scritti in EKF_UAV
pN = stati_val(1); pE = stati_val(2); pD = stati_val(3);
phi = stati_val(7); theta = stati_val(8); psi = stati_val(9);
b_a = stati_val(10:12).';

f_mis = ingressi_val(1:3).';
p_g = ingressi_val(4); q_g = ingressi_val(5); r_g = ingressi_val(6);

g_test   = cost_val(1);
m_vec    = cost_val(2:4).';
stazioni = reshape(stazioni_val, 2, 3).';

c_phi = cos(phi);   s_phi = sin(phi);
c_th  = cos(theta); s_th  = sin(theta);
c_psi = cos(psi);   s_psi = sin(psi);
t_th  = tan(theta);

Cn2b = [ c_th*c_psi,                        c_th*s_psi,                       -s_th;
    s_phi*s_th*c_psi - c_phi*s_psi,    s_phi*s_th*s_psi + c_phi*c_psi,    s_phi*c_th;
    c_phi*s_th*c_psi + s_phi*s_psi,    c_phi*s_th*s_psi - s_phi*c_psi,    c_phi*c_th ];
Cb2n = Cn2b.';

dC_dphi = [ 0, 0, 0;
    c_phi*s_th*c_psi + s_phi*s_psi,  c_phi*s_th*s_psi - s_phi*c_psi,  c_phi*c_th;
    -s_phi*s_th*c_psi + c_phi*s_psi, -s_phi*s_th*s_psi - c_phi*c_psi, -s_phi*c_th ];

dC_dth  = [ -s_th*c_psi,       -s_th*s_psi,       -c_th;
    s_phi*c_th*c_psi,  s_phi*c_th*s_psi, -s_phi*s_th;
    c_phi*c_th*c_psi,  c_phi*c_th*s_psi, -c_phi*s_th ];

dC_dpsi = [ -c_th*s_psi,                       c_th*c_psi,                      0;
    -s_phi*s_th*s_psi - c_phi*c_psi,   s_phi*s_th*c_psi - c_phi*s_psi,  0;
    -c_phi*s_th*s_psi + s_phi*c_psi,   c_phi*s_th*c_psi + s_phi*s_psi,  0 ];

% --- Matrice A analitica (da predizione_ekf) ---
f_vera = f_mis - b_a;
A_ekf = zeros(12, 12);
A_ekf(1:3, 4:6)   = eye(3);
A_ekf(4:6, 7:9)   = [dC_dphi.' * f_vera, dC_dth.' * f_vera, dC_dpsi.' * f_vera];
A_ekf(4:6, 10:12) = -Cb2n;
A_ekf(7:9, 7:9)   = [
    t_th*(q_g*c_phi - r_g*s_phi),   (q_g*s_phi + r_g*c_phi)/(c_th^2),        0;
    -(q_g*s_phi + r_g*c_phi),         0,                                      0;
    (q_g*c_phi - r_g*s_phi)/c_th,    s_th*(q_g*s_phi + r_g*c_phi)/(c_th^2),   0
    ];

% --- Matrici H analitiche (da correzione_ekf) ---
H_acc_ekf = zeros(3, 12);
H_acc_ekf(1:3, 7:9) = [
    0,                    g_test*c_th,          0;
    -g_test*c_phi*c_th,    g_test*s_phi*s_th,    0;
    g_test*s_phi*c_th,    g_test*c_phi*s_th,    0
    ];
H_acc_ekf(1:3, 10:12) = eye(3);

H_mag_ekf = zeros(3, 12);
H_mag_ekf(1:3, 7:9) = [dC_dphi*m_vec, dC_dth*m_vec, dC_dpsi*m_vec];

H_bo_ekf = zeros(3, 12);
for i = 1:3
    deltaN = stazioni(i, 1) - pN;
    deltaE = stazioni(i, 2) - pE;
    d2     = deltaN^2 + deltaE^2;
    H_bo_ekf(i, 1:2) = [deltaE/d2, -deltaN/d2];
end

H_alt_ekf = zeros(1, 12);
H_alt_ekf(1, 3) = 1;

% --- Calcolo norme degli scarti ---
err_A   = norm(A_ekf     - A_num);
err_acc = norm(H_acc_ekf - H_dam_num(1:3, :));
err_mag = norm(H_mag_ekf - H_dam_num(4:6, :));
err_bo  = norm(H_bo_ekf  - H_bo_num);
err_alt = norm(H_alt_ekf - H_alt_num);

fprintf('\n--- VERIFICA NUMERICA JACOBIANI (Analitico vs Simbolico) ---\n');
fprintf('||A_ekf     - A_sym||     = %.3e\n', err_A);
fprintf('||H_acc_ekf - H_acc_sym|| = %.3e\n', err_acc);
fprintf('||H_mag_ekf - H_mag_sym|| = %.3e\n', err_mag);
fprintf('||H_bo_ekf  - H_bo_sym||  = %.3e\n', err_bo);
fprintf('||H_alt_ekf - H_alt_sym|| = %.3e\n', err_alt);

assert(max([err_A, err_acc, err_mag, err_bo, err_alt]) < 1e-12, ...
    'Discrepanza negli Jacobiani analitici!');
fprintf('ESITO: Tutti gli Jacobiani analitici coincidono con i simbolici (< 1e-12).\n');

%% 7. Verifica di osservabilità lungo la traiettoria (Sezione 6)
if exist('ground_truth_uav.mat', 'file')
    gt       = load('ground_truth_uav.mat');
    step_s   = round(1 / gt.ST);            % 1 punto al secondo
    idx_list = 1:step_s:length(gt.time);
    n_pts    = length(idx_list);

    r_no_baro  = zeros(n_pts, 1);
    r_con_baro = zeros(n_pts, 1);
    m_vec_tr   = [23.2; 1.4; 40.3];
    g_tr       = gt.g;
    g_n_tr     = gt.g_n;
    staz_tr    = gt.stazioni(:, 1:2);       % coordinate NE [m]

    for m = 1:n_pts
        k     = idx_list(m);
        pN_k  = gt.pos_f(k, 1);  pE_k = gt.pos_f(k, 2);
        phi_k = gt.rpy(k, 1);    th_k = gt.rpy(k, 2);   psi_k = gt.rpy(k, 3);
        q_k   = gt.pqr(k, 2);    r_k  = gt.pqr(k, 3);

        Cn2b_k   = gt.rm_all(:, :, k);
        Cb2n_k   = Cn2b_k.';
        f_vera_k = Cn2b_k * (gt.acc_n_f(k, :).' - g_n_tr); % f_mis - b_a

        cp = cos(phi_k); sp = sin(phi_k);
        ct = cos(th_k);  st = sin(th_k);
        cy = cos(psi_k); sy = sin(psi_k);
        tt = tan(th_k);

        dCp = [ 0, 0, 0;
            cp*st*cy + sp*sy,  cp*st*sy - sp*cy,  cp*ct;
            -sp*st*cy + cp*sy, -sp*st*sy - cp*cy, -sp*ct ];
        dCt = [-st*cy, -st*sy, -ct;
            sp*ct*cy, sp*ct*sy, -sp*st;
            cp*ct*cy, cp*ct*sy, -cp*st ];
        dCy = [-ct*sy, ct*cy, 0;
            -sp*st*sy - cp*cy, sp*st*cy - cp*sy, 0;
            -cp*st*sy + sp*cy, cp*st*cy + sp*sy, 0 ];

        A_k = zeros(12, 12);
        A_k(1:3, 4:6)   = eye(3);
        A_k(4:6, 7:9)   = [dCp.' * f_vera_k, dCt.' * f_vera_k, dCy.' * f_vera_k];
        A_k(4:6, 10:12) = -Cb2n_k;
        A_k(7:9, 7:9)   = [ tt*(q_k*cp - r_k*sp),  (q_k*sp + r_k*cp)/(ct^2), 0;
            -(q_k*sp + r_k*cp),       0,                       0;
            (q_k*cp - r_k*sp)/ct,  st*(q_k*sp + r_k*cp)/(ct^2), 0 ];

        H_acc_k = zeros(3, 12);
        H_acc_k(1:3, 7:9)   = [0, g_tr*ct, 0; -g_tr*cp*ct, g_tr*sp*st, 0; g_tr*sp*ct, g_tr*cp*st, 0];
        H_acc_k(1:3, 10:12) = eye(3);

        H_mag_k = zeros(3, 12);
        H_mag_k(1:3, 7:9) = [dCp*m_vec_tr, dCt*m_vec_tr, dCy*m_vec_tr];

        H_bo_k = zeros(3, 12);
        for i = 1:3
            dN = staz_tr(i, 1) - pN_k;
            dE = staz_tr(i, 2) - pE_k;
            d2 = dN^2 + dE^2;
            H_bo_k(i, 1:2) = [dE/d2, -dN/d2];
        end

        H_alt_k = zeros(1, 12);
        H_alt_k(1, 3) = 1;

        H1_k = [H_acc_k; H_mag_k; H_bo_k];
        H2_k = [H1_k; H_alt_k];

        O1_k = zeros(9*12, 12);
        O2_k = zeros(10*12, 12);
        Ap = eye(12);
        for i = 1:12
            O1_k(9*(i-1)+1 : 9*i, :)   = H1_k * Ap;
            O2_k(10*(i-1)+1 : 10*i, :) = H2_k * Ap;
            Ap = Ap * A_k;
        end

        r_no_baro(m)  = rank(O1_k);
        r_con_baro(m) = rank(O2_k);
    end

    fprintf('\n--- OSSERVABILITA LUNGO LA TRAIETTORIA (%d punti @ 1 Hz) ---\n', n_pts);
    fprintf('Senza barometro -> min: %d, max: %d (/12)\n', min(r_no_baro), max(r_no_baro));
    fprintf('Con barometro   -> min: %d, max: %d (/12)\n', min(r_con_baro), max(r_con_baro));
end