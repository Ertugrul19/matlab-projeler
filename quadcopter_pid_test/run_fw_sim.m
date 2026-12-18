%% run_fw_sim.m
% dron/Core FIRMWARE'inin KAPALI DEVRE kopyasi:
%   gercek plant (quad_deriv.m)  +  firmware ile birebir tek-donguli PID
%   (fw_pid_update.m)  +  IMU complementary filtre kopyasi (fw_imu_filter.m)
%   +  firmware X mikseri,  100 Hz.
%
% Kullanim:
%   run_fw_sim                              % main.c'deki mevcut kazanclar
%   GAINS = fw_gains_tuned;  run_fw_sim     % oneri kazanclar
%
% NOT: firmware TEK DONGULU "level mode" (aci + gyro -> us). MATLAB'daki
% cascade sim (run_quad_pid_test_real.m) BASKA bir mimari; bu dosya firmware'e
% karsilik gelen olan.
%
% Kazanc secmek icin (calistirmadan ONCE):  GAINS = fw_gains_tuned;
% (bu script 'clear' YAPMAZ ki GAINS silinmesin). Fonksiyon surumu: fw_sim.m
clc; close all;
rng(3);

if ~exist('GAINS','var') || isempty(GAINS), GAINS = fw_gains_current(); end
p  = quad_params();
fw = fw_model_params();
g  = GAINS;

ns.gyro = 0.7;      % HAM jiroskop gurultu std (dps)
ns.acc  = 0.30;     % ivme-tabanli aci gurultu std (deg)

dt   = fw.dt;                 % 0.01 s
Tend = 12;
N    = round(Tend/dt);
dt_dyn = 1e-3;  nsub = round(dt/dt_dyn);

% --- us -> tek motor itkisi, ve hover us ---
usToF = @(us) fw.F_motor_max .* ...
        (max(us - fw.us_thrust0, 0) ./ (fw.us_ref_max - fw.us_thrust0)).^fw.thrust_exp;
us_hover = fw.us_thrust0 + (fw.us_ref_max - fw.us_thrust0) * ...
           (p.m*p.g / (4*fw.F_motor_max))^(1/fw.thrust_exp);
kslope = fw.F_motor_max*fw.thrust_exp*(us_hover - fw.us_thrust0) / ...
         (fw.us_ref_max - fw.us_thrust0)^2;            % N/us  (hover civari lineer egim)

% --- durumlar ---
x = zeros(16,1);
x(13:16) = usToF(us_hover);
f = struct('roll_deg',0, 'pitch_deg',0, 'gyro_x_dps',0, 'gyro_y_dps',0);

if isfield(p,'ctrl_delay_s'), dSteps = max(0, round(p.ctrl_delay_s/dt)); else, dSteps = 0; end
FcmdBuf = repmat(x(13:16), 1, dSteps+1);

L.t = zeros(N,1); L.roll = zeros(N,1); L.pitch = zeros(N,1); L.yawrate = zeros(N,1);
L.sp = zeros(N,3); L.mix = zeros(N,3); L.mus = zeros(N,4);

for k = 1:N
    t  = (k-1)*dt;
    sp = fw_setpoint(t);

    % --- IMU filtre (firmware kopyasi) ---
    f = fw_imu_filter(f, rad2deg(x(7)), rad2deg(x(8)), ...
                      rad2deg(x(10)), rad2deg(x(11)), dt, fw, ns);
    yaw_rate_meas = rad2deg(x(12)) + ns.gyro*randn();

    % --- 3 PID: firmware ile ayni cagri (main.c 778-792) ---
    g.roll  = fw_pid_update(g.roll,  sp.roll_deg,  f.roll_deg,   f.gyro_x_dps,  dt);
    g.pitch = fw_pid_update(g.pitch, sp.pitch_deg, f.pitch_deg,  f.gyro_y_dps,  dt);
    g.yaw   = fw_pid_update(g.yaw,   sp.yaw_dps,   yaw_rate_meas, 0.0,          dt);

    roll_mix  = clamp_(g.roll.output,  fw.corr_limit);
    pitch_mix = clamp_(g.pitch.output, fw.corr_limit);
    yaw_mix   = clamp_(g.yaw.output,   fw.corr_limit);

    % --- firmware X mikseri (motor_control.c 266-273). base = hover us ---
    base = us_hover;
    ysim = -yaw_mix;    % SIM-ONLY yaw isaret koprusu (README'ye bak; firmware hatasi DEGIL)
    m_fw = [ base + roll_mix + pitch_mix - ysim;     % M1 on-sol  (PA6)
             base - roll_mix + pitch_mix + ysim;     % M2 on-sag  (PA7)
             base + roll_mix - pitch_mix + ysim;     % M3 arka-sol(PB0)
             base - roll_mix - pitch_mix - ysim ];   % M4 arka-sag(PB1)
    m_fw = min(max(m_fw, fw.us_idle), fw.us_out_max);

    Fcmd = usToF(m_fw);
    Fcmd = Fcmd([3 4 2 1]);          % firmware motor sirasi -> quad_deriv sirasi

    FcmdBuf = [FcmdBuf(:,2:end), Fcmd];
    Fapp = FcmdBuf(:,1);

    for j = 1:nsub
        k1 = quad_deriv(x,               Fapp, p);
        k2 = quad_deriv(x + dt_dyn/2*k1, Fapp, p);
        k3 = quad_deriv(x + dt_dyn/2*k2, Fapp, p);
        k4 = quad_deriv(x + dt_dyn*k3,   Fapp, p);
        x  = x + dt_dyn/6*(k1 + 2*k2 + 2*k3 + k4);
    end

    L.t(k) = t;
    L.roll(k) = rad2deg(x(7)); L.pitch(k) = rad2deg(x(8)); L.yawrate(k) = rad2deg(x(12));
    L.sp(k,:)  = [sp.roll_deg sp.pitch_deg sp.yaw_dps];
    L.mix(k,:) = [roll_mix pitch_mix yaw_mix];
    L.mus(k,:) = m_fw.';
end

if any(~isfinite([L.roll;L.pitch;L.yawrate]))
    warning('SIM KARARSIZ. Kazanclar (ozellikle Kp) bu plant icin cok agresif.');
end

%% ---- grafikler ----
figure('Name','FW sim: tutum cevabi','Position',[80 60 920 660]);
subplot(3,1,1); plot(L.t,L.roll,'b', L.t,L.sp(:,1),'k--','LineWidth',1); grid on;
ylabel('Roll (deg)'); legend('gercek','setpoint','Location','best');
title(sprintf('us_{hover}=%.0f   kslope=%.4g N/us   (Kp=%.2f Ki=%.2f Kd=%.2f)', ...
      us_hover, kslope, g.roll.kp, g.roll.ki, g.roll.kd));
subplot(3,1,2); plot(L.t,L.pitch,'b', L.t,L.sp(:,2),'k--','LineWidth',1); grid on;
ylabel('Pitch (deg)');
subplot(3,1,3); plot(L.t,L.yawrate,'b', L.t,L.sp(:,3),'k--','LineWidth',1); grid on;
ylabel('Yaw rate (deg/s)'); xlabel('Zaman (s)');

figure('Name','FW sim: motor us / duzeltme','Position',[110 90 920 480]);
subplot(2,1,1); plot(L.t,L.mus); grid on; ylabel('motor us');
legend('M1','M2','M3','M4','Location','best'); yline(fw.us_out_max,'r:'); yline(fw.us_idle,'r:');
subplot(2,1,2); plot(L.t,L.mix); grid on; ylabel('mix us'); xlabel('Zaman (s)');
legend('roll','pitch','yaw','Location','best');
yline(fw.corr_limit,'r:'); yline(-fw.corr_limit,'r:');

%% ---- metrikler ----
iR = L.t>=1 & L.t<4;  iP = L.t>=5 & L.t<8;  iY = L.t>=9 & L.t<11;
mR = calc_step_metrics(L.t(iR), L.roll(iR),  0, 8);
mP = calc_step_metrics(L.t(iP), L.pitch(iP), 0, 8);
mY = calc_step_metrics(L.t(iY), L.yawrate(iY), 0, 40);
fprintf('\n--- FIRMWARE SIM metrikleri ---\n');
fprintf('%-10s %9s %13s %12s %10s\n','Eksen','Rise(s)','Overshoot(%)','Settle(s)','SS hata');
prn_('Roll', mR); prn_('Pitch', mP); prn_('YawRate', mY);

ring = max(abs(L.roll(L.t>=2.5 & L.t<3.9) - 8));   % yukselme sonrasi setpoint sapmasi
if ring > 1.0
    fprintf(['\nUYARI: roll oturduktan sonra setpoint''ten ~%.1f deg sapma (salinim).\n' ...
             '  -> Kd arttir (once), sonra gerekiyorsa Kp azalt.\n'], ring);
end

% ================= yerel fonksiyonlar =================
function sp = fw_setpoint(t)
sp.roll_deg = 0; sp.pitch_deg = 0; sp.yaw_dps = 0;
if t >= 1 && t < 4,   sp.roll_deg  = 8;   end
if t >= 5 && t < 8,   sp.pitch_deg = 8;   end
if t >= 9 && t < 11,  sp.yaw_dps   = 40;  end
end

function v = clamp_(v, lim)
v = max(min(v, lim), -lim);
end

function prn_(name, m)
fprintf('%-10s %9.3f %13.1f %12.3f %10.3f\n', ...
        name, m.rise_time, m.overshoot_pct, m.settling_time, m.ss_error);
end
