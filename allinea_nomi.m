clear; clc; close all;
load('sensor_data_uav.mat'); % Carica ST = 0.005, pos_f, vel_n_f, rpy, pqr, f_b_id, f_b_meas, w_b_meas, ...


% Variabili lette dai blocchi [time ...] di Simulink:
acc   = f_b_id;    % IDEALE: bias e rumore li aggiunge "basic sensor model ACC"
vel_n = vel_n_f;   % Ground truth velocità
pos   = pos_f;     % Ground truth posizione
% rpy è già presente con lo stesso nome nel .mat