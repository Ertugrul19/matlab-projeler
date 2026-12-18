%% run_sysid_sim.m
% SENTETIK "ucus logu" uretir: gercekci (gurultulu) simulasyonu chirp ile
% uyarir ve ESP32/SD logunun formatinda (LOG_FORMAT.md) bir CSV yazar.
%
% AMAC: donanim gelmeden ONCE tum MATLAB zincirini test etmek --
%   import_flight_log -> identify_rate_plant -> retune_from_id
% ve bilinen quad_params degerlerini (Ixx, tau_motor) geri kurtarabildigini
% dogrulamak. Gercek log geldiginde ayni komutlar birebir calisir.
clear; clc; close all;
rng(7);

p   = quad_params();
s   = mpu6050_model();
gn  = init_gains_real();

dt_ctrl = 1/s.i2cRate;          % gercekci dongu hizi
dt_dyn  = 5e-4;
Tend    = 30;                   % 0-10 roll, 10-20 pitch, 20-30 yaw chirp
N       = round(Tend/dt_ctrl);
nsub    = round(dt_ctrl/dt_dyn);

% "gercek" itki haritasi: hover ~ %50 komutta olsun ( sum F = m g )
vnom    = 3*3.7;
kf_true = p.m*p.g / (4 * 0.5^2);          % F_i = kf_true*(V/Vnom)*cmd_i^2

% saf gecikme (run_quad_pid_test* ile ayni mantik)
if isfield(p,'ctrl_delay_s'), dSteps = max(0,round(p.ctrl_delay_s/dt_ctrl)); else, dSteps = 0; end

x = zeros(16,1);  x(13:16) = p.m*p.g/4;
att.phi = 0; att.theta = 0; att.psi = 0; att.gyroBias = zeros(3,1);
FcmdBuf = repmat(x(13:16), 1, dSteps+1);

chirpCfg = struct('f0',0.4, 'f1',60, 'Tseg',10, 'guard',0.3, ...
                  'amp', 0.35, 'nAx',3);          % amp: Newton (motor kuvveti perturbasyonu)
axPattern = [ +1 -1 -1 +1;      % roll
              -1 -1 +1 +1;      % pitch
              -1 +1 -1 +1 ];    % yaw

cols = {'t_us','dt_us', ...
        'gyro_x','gyro_y','gyro_z','gyroraw_x','gyroraw_y','gyroraw_z', ...
        'acc_x','acc_y','acc_z','att_phi','att_theta','att_psi', ...
        'sp_phi','sp_theta','sp_psi','sp_p','sp_q','sp_r', ...
        'm1','m2','m3','m4','erpm1','erpm2','erpm3','erpm4','vbat','sysid'};
D = zeros(N, numel(cols));

for k = 1:N
    t = (k-1)*dt_ctrl;
    sp = struct('x',0,'y',0,'z',2,'phi',0,'theta',0,'psi',0);

    [FcmdNew, gn, att] = quad_controller_real(att, x, sp, gn, dt_ctrl, p, s);

    % --- chirp uyarimi: plant girisine (mixer cikisi) additif ---
    c = make_sysid_chirp(t, chirpCfg);
    if c.active
        FcmdNew = FcmdNew + c.val * axPattern(c.axis, :).';
    end
    FcmdNew = min(max(FcmdNew, 0), p.Fmax);

    % --- saf gecikme FIFO ---
    FcmdBuf = [FcmdBuf(:,2:end), FcmdNew];
    Fcmd_applied = FcmdBuf(:,1);

    % --- dinamik entegrasyon ---
    for j = 1:nsub
        k1 = quad_deriv(x,               Fcmd_applied, p);
        k2 = quad_deriv(x + dt_dyn/2*k1, Fcmd_applied, p);
        k3 = quad_deriv(x + dt_dyn/2*k2, Fcmd_applied, p);
        k4 = quad_deriv(x + dt_dyn*k3,   Fcmd_applied, p);
        x  = x + dt_dyn/6*(k1 + 2*k2 + 2*k3 + k4);
    end

    % --- log satiri: ESP32'nin GORECEGI olculer ---
    vbat = vnom - 0.6*(t/Tend);                          % hafif voltaj dususu (sag)
    % ESP32 gercekte MOTOR KOMUTUNU loglar (gerceklesen itkiyi degil) ->
    % Fcmd_applied (komut) uzerinden normalize komut uret. Boylece motor
    % gecikmesi (tau_motor) kimliklendirmede gorunur kalir.
    mcmd = sqrt( max(Fcmd_applied,0) ./ (kf_true*(vbat/vnom)) );
    mcmd = min(max(mcmd, 0), 1);

    gyroTrue = x(10:12);
    gyroRaw  = gyroTrue + s.gyroNoiseStd*randn(3,1);
    gyroFilt = gyroRaw;                                  % (FC ic filtresi ayrica; burada ~ayni)
    accBody  = [0; 0; sum(x(13:16))/p.m] + s.accelNoiseStd*randn(3,1);

    sysidFlag = double(c.active);

    D(k,:) = [ round(t*1e6), round(dt_ctrl*1e6), ...
               gyroFilt.', gyroRaw.', accBody.', ...
               att.phi, att.theta, att.psi, ...
               sp.phi, sp.theta, sp.psi, 0, 0, 0, ...
               mcmd.', 0, 0, 0, 0, vbat, sysidFlag ];
end

outFile = fullfile(fileparts(mfilename('fullpath')), 'synthetic_flight_log.csv');
writetable(array2table(D, 'VariableNames', cols), outFile);

fprintf('YAZILDI: %s  (%d satir, %.0f Hz, %.0f s)\n', outFile, N, 1/dt_ctrl, Tend);
fprintf('\nDOGRULAMA HEDEFI:  Ixx = %.5g kg m^2   tau_motor = %.3f s\n', p.Ixx, p.tau_motor);
fprintf('\nSonraki adimlar:\n');
fprintf('  L  = import_flight_log(''synthetic_flight_log.csv'');\n');
fprintf('  Rr = identify_rate_plant(L, ''roll'',  true);\n');
fprintf('  Rp = identify_rate_plant(L, ''pitch'', true);\n');
fprintf('  Ry = identify_rate_plant(L, ''yaw'');\n');
fprintf('  g  = retune_from_id(Rr, Rp, Ry);\n');
