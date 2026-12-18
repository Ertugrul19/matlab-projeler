function [Fcmd, gains, att] = quad_controller_real(att, x_true, sp, gains, dt, p, s)
% GERCEKCI kontrolcu: STM32F411CEU6 + MPU6050 kartinizda GERCEKTE
% olacaklari modelleyen surum (quad_controller.m'nin "ideal" halinin aksine).
%   - Roll/Pitch/Yaw: MPU6050'nin gurultulu ivme+jiroskop verisinden
%     tamamlayici filtre ile tahmin edilir (attitude_estimator.m). Kontrolcu
%     "gercek" aciyi DEGIL, bu tahmini (att.*) gorur.
%   - Ic hiz (rate) donguleri de gurultulu jiroskop olcumunu kullanir.
%   - Turev (D) terimleri alcak gecis filtresinden gecirilir, yoksa gercek
%     sensor gurultusu motorlari titretir.
%   - Konum tutma (x,y) YOK: MPU6050 pozisyon olcemez.
%   - Irtifa (z): MPU6050'de irtifa sensoru YOK (barometre/GPS gerekir).
%     Burada sadece testin havada sabit kalabilmesi icin GERCEK (truth) z
%     kullanilarak "ideal" birakildi; kartinizda otomatik irtifa tutma yoktur.

[att, gyroMeas] = attitude_estimator(att, x_true, dt, s);

pos = x_true(1:3);

% --- Irtifa (bkz. yukaridaki NOT) ---
ez = sp.z - pos(3);
[Tdelta, gains.z] = pid_update(gains.z, ez, dt, -p.m*p.g*0.9, p.m*p.g*1.0);
T = p.m*p.g + Tdelta;
T = min(max(T, 0), 4*p.Fmax);

% --- Tutum aci donguleri: TAHMIN EDILEN aciya (att) gore ---
phi_sp = sp.phi; theta_sp = sp.theta;

[p_sp, gains.phi]   = pid_update(gains.phi,   phi_sp   - att.phi,   dt, -4, 4);
[q_sp, gains.theta] = pid_update(gains.theta, theta_sp - att.theta, dt, -4, 4);
[r_sp, gains.psi]   = pid_update(gains.psi,   sp.psi   - att.psi,   dt, -3, 3);

% --- Ic hiz (rate) donguleri: gurultulu jiroskop + filtreli D terimi ---
[taux, gains.p] = pid_update_filtered(gains.p, p_sp - gyroMeas(1), dt, -2, 2, s.dFilterHz);
[tauy, gains.q] = pid_update_filtered(gains.q, q_sp - gyroMeas(2), dt, -2, 2, s.dFilterHz);
[tauz, gains.r] = pid_update_filtered(gains.r, r_sp - gyroMeas(3), dt, -1, 1, s.dFilterHz);

Fcmd = quad_mixer(T, taux, tauy, tauz, p);
end
