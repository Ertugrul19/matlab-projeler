function [att, gyroMeas] = attitude_estimator(att, x_true, dt, s)
% MPU6050'den okunan (gurultulu) ivme+jiroskop verisiyle roll/pitch/yaw
% tahmini yapan tamamlayici filtre (complementary filter).
% Gercek kartta da ayni mantik calisir: ivmeolcer sadece roll/pitch'i
% (yercekimi yonunden) verebilir; yaw icin referans yoktur (magnetometre yok).
%
% att    : onceki tahmin durumu (phi,theta,psi,gyroBias)
% x_true : simulasyondaki GERCEK durum vektoru (16x1) - "gercek dunya"
% dt     : kontrol donguesu adimi (s)
% s      : mpu6050_model() ciktisi

phi_t = x_true(7); theta_t = x_true(8);
pqr_t = x_true(10:12);

% --- Gurultulu jiroskop olcumu (yavas bias kaymasi + beyaz gurultu) ---
att.gyroBias = att.gyroBias + s.gyroBiasDrift*sqrt(dt)*randn(3,1);
gyroMeas = pqr_t + att.gyroBias + s.gyroNoiseStd*randn(3,1);

% --- Gurultulu ivmeolcer -> roll/pitch tahmini (sadece hover'a yakinken guvenilir) ---
phi_acc   = phi_t   + (s.accelNoiseStd/9.81)*randn();
theta_acc = theta_t + (s.accelNoiseStd/9.81)*randn();

% --- Jiroskopu bir onceki tahmin etrafinda integre et ---
phidot_g   = gyroMeas(1) + gyroMeas(2)*sin(att.phi)*tan(att.theta) + gyroMeas(3)*cos(att.phi)*tan(att.theta);
thetadot_g = gyroMeas(2)*cos(att.phi) - gyroMeas(3)*sin(att.phi);
psidot_g   = (gyroMeas(2)*sin(att.phi) + gyroMeas(3)*cos(att.phi))/cos(att.theta);

phi_gyro   = att.phi   + phidot_g*dt;
theta_gyro = att.theta + thetadot_g*dt;

% --- Tamamlayici filtre: jiroskop (hizli/kisa vadede dogru) + ivmeolcer (uzun vadede dogru) ---
att.phi   = s.cfAlpha*phi_gyro   + (1-s.cfAlpha)*phi_acc;
att.theta = s.cfAlpha*theta_gyro + (1-s.cfAlpha)*theta_acc;
att.psi   = att.psi + psidot_g*dt;   % manyetometre yok -> sadece jiroskop, zamanla surukler
end
