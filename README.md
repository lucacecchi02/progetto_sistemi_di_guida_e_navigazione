# Navigazione di un quadricottero con EKF a 12 stati

Progetto SGN in MATLAB/Simulink (configurazione C-F-E-Ag-DAM-BO). Un quadricottero esegue un rilievo double-grid che segue il terreno. La sua navigazione è stimata con un filtro di Kalman esteso e confrontata con la meccanizzazione inerziale in anello aperto.

## Scenario

- **Missione:** 660 s, con tre strisciate Est-Ovest a 55 m AGL, discesa elicoidale e tre strisciate Nord-Sud a 30 m AGL. Raggio di virata 25 m.
- **Terreno:** versante con pendenza +6% verso Est e +4% verso Nord.
- **Stazioni bearing-only** (NED, m): S1 `[340, -20, -8]`, S2 `[130, -141, -15]`, S3 `[130, 101, -10]`.
- **Assetto:** ricavato dalla dinamica a spinta pura con rotor drag lineare (`k_d = 0.28 s^-1`).

## Stato stimato

`x = [p_N p_E p_D | v_N v_E v_D | phi theta psi | b_ax b_ay b_az]`

Terna di navigazione NED, angoli di Eulero ZYX.

## Sensori simulati

Nella simulazione, rumori e bias sono aggiunti **dentro il modello Simulink** a partire dai segnali ideali.

| Sensore | Frequenza | Rumore (1σ) | Seme |
|---|---|---|---|
| Accelerometro (BMI088) | 200 Hz | 0.0319 m/s² | `[1 2 3]` |
| Giroscopio (BMI088) | 200 Hz | 3.46e-3 rad/s | `[4 5 6]` |
| Magnetometro (LIS3MDL) | 100 Hz | 0.30 µT | `[7 8 9]` |
| Barometro (BMP388) | 20 Hz | 0.25 m | `24` |
| Bearing-only, 3 stazioni | 5 Hz | 0.7° | `[21 22 23]` |

- **Bias costante dell'accelerometro:** `[0.035, -0.045, 0.025]` m/s² (il giroscopio è simulato senza bias).
- **Campo geomagnetico di riferimento (schema DAM, area di Pisa, NED):** `[23.2, 1.4, 40.3]` µT.

`genera_sensori.m` produce anche misure rumorose proprie (`rng(42, 'twister')`, bearing-only a 2 Hz), che il modello Simulink non usa.

## File

| File | Funzione |
|---|---|
| `traiettoria_uav.m` | Genera la traiettoria, l'assetto e le velocità angolari di riferimento |
| `genera_sensori.m` | Simula i sensori multi-rate e salva `sensor_data_uav.mat` |
| `allinea_nomi.m` | Carica i dati e prepara le variabili per Simulink |
| `verifica_osservabilita.m` | Controlla gli Jacobiani con il calcolo simbolico e il rango di osservabilità |
| `validazione_ekf.m` | Calcola RMSE e consistenza ±3σ, esporta le figure riassuntive |
| `esporta_tutte_figure_relazione.m` | Esporta i singoli grafici in PDF e PNG |

## Requisiti

- MATLAB e Simulink
- Navigation Toolbox o Sensor Fusion and Tracking Toolbox (`waypointTrajectory`, `quaternion`, `rotm2eul`)
- Symbolic Math Toolbox (`verifica_osservabilita.m`)
- Facoltativi: Control System Toolbox e Signal Processing Toolbox (`traiettoria_uav.m` prevede un'alternativa)

## Esecuzione

1. `traiettoria_uav.m`
2. `genera_sensori.m`
3. `allinea_nomi.m`
4. Eseguire `navigation_filter_flat_earth.slx`.
5. Eseguire `save('risultati_ekf_uav.mat', 'out');` nella Command Window.
6. `validazione_ekf.m`
7. `esporta_tutte_figure_relazione.m`

`verifica_osservabilita.m` si può lanciare in qualsiasi momento dopo il passo 1. L'analisi lungo la traiettoria richiede `ground_truth_uav.mat`.

## Modello Simulink

File: `navigation_filter_flat_earth.slx` (salvato con R2026b). Solver discreto a passo fisso `ST` = 0.005 s, durata `time(end)`.

| Blocco | Funzione |
|---|---|
| `basic sensor model ACC / GYRO / MAG` | Sensori inerziali e magnetometro |
| `barometro`, `BO` | Misure di quota e azimut, con il relativo istante di campionamento |
| `Attitude Mechanization` | Integrazione trapezoidale degli angoli di Eulero (misure rumorose) |
| `flat earth POS VEL mechanization` | Velocità e posizione in anello aperto (misure rumorose) |
| Blocchi `EXACT` / `exact` | Stessa meccanizzazione con ingressi ideali |
| `Navigation Filter EKF` | Filtro a 12 stati (implementato come blocco *MATLAB Function* interno al modello) |

### Filtro EKF

- **Predizione (200 Hz):** integrazione di Eulero con accelerometro e giroscopio come ingressi, `F = I + A*dt`.
- **Correzione multi-rate:** accelerometro (200 Hz), magnetometro (100 Hz), barometro (20 Hz), bearing-only (5 Hz). Le misure lente entrano solo quando arriva un nuovo campione. Covarianza aggiornata in forma di Joseph.
- **Accelerometro come misura di assetto:** il modello assume condizioni quasi statiche. È sempre attivo, con deviazione standard aumentata a 2 m/s² per tollerare le accelerazioni di manovra.
- **Inizializzazione:** posizione, velocità e assetto dal riferimento, bias a zero.
- **P0 (1σ):** posizione `[1, 1, 0.71]` m, velocità `[0.71, 0.71, 0.45]` m/s, assetto 5°, bias 0.03 m/s².
- **Q per passo (diagonale, varianze):** posizione `1e-7`, velocità `2*(sigma_acc*dt)^2`, assetto `2*(sigma_gyr*dt)^2`, bias `1e-11`.

### Uscite

- `X_hat_out`, `P_out`: stima e covarianza
- `pos_mech`, `vel_mech`, `rpy_mech`: meccanizzazione con misure rumorose
- `pos_mech_id`, `vel_mech_id`, `rpy_mech_id`: meccanizzazione con ingressi ideali
- `Acc_meas`, `Omega_meas`, `mag_meas`, `Baro_meas`, `BO_meas`: misure simulate

Gli script di analisi le leggono dal workspace o dall'oggetto `out`.

## Output

- `figure_relazione/`
- `traj_3d_uav.png`
- `ground_truth_uav.mat`
- `sensor_data_uav.mat`
- `risultati_ekf_uav.mat`
