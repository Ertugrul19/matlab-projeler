%% run_quad_pid_test_real.m
% STM32F411CEU6 + MPU6050 kartinizin GERCEKTE goreceklerini modelleyen
% test: sensor gurultusu, tamamlayici filtre (complementary filter) ile
% aci tahmini, filtreli PID turev terimi ve gercekci I2C dongu hizini
% kullanir. Ideal (mukemmel state feedback) surumle karsilastirmak icin
% run_quad_pid_test.m dosyasina bakin.
%
% NOT: MPU6050 irtifa/pozisyon olcemez (barometre/GPS yok). Bu yuzden
% irtifa donguesu burada "ideal" birakildi (sadece havada sabit tutmak
% icindir) - kartinizda gaz elle verilir, otomatik irtifa tutma YOKTUR.
% Onemli olan bu testte ROLL/PITCH/YAW cevaplaridir.
clear; clc; close all;
rng(1);   % tekrarlanabilir sensor gurultusu; farkli tohum icin degistirin

p     = quad_params();
s     = mpu6050_model();
gains = init_gains_real();

dt_ctrl = 1/s.i2cRate;   % STM32F411 + MPU6050 (I2C) icin gercekci dongu hizi
dt_dyn  = 0.001;
Tend    = 20;
N       = round(Tend/dt_ctrl);
nsub    = round(dt_ctrl/dt_dyn);

x = zeros(16,1);
x(13:16) = p.m*p.g/4;

att.phi = 0; att.theta = 0; att.psi = 0; att.gyroBias = zeros(3,1);

% --- kontrol -> tahrik SAF gecikmesi (I2C okuma + hesap + ESC guncelleme) ---
if isfield(p,'ctrl_delay_s'), dSteps = max(0, round(p.ctrl_delay_s/dt_ctrl)); else, dSteps = 0; end
FcmdBuf = repmat(x(13:16), 1, dSteps+1);

log.t    = zeros(N,1);
log.x    = zeros(N,16);
log.att  = zeros(N,3);
log.Fcmd = zeros(N,4);
log.spz   = zeros(N,1);
log.spphi = zeros(N,1);
log.spthe = zeros(N,1);
log.sppsi = zeros(N,1);

for k = 1:N
    t  = (k-1)*dt_ctrl;
    sp = get_setpoint(t);

    [FcmdNew, gains, att] = quad_controller_real(att, x, sp, gains, dt_ctrl, p, s);
    FcmdBuf = [FcmdBuf(:,2:end), FcmdNew];
    Fcmd    = FcmdBuf(:,1);   % dSteps kadar geciktirilmis komut uygulanir

    for j = 1:nsub
        k1 = quad_deriv(x,               Fcmd, p);
        k2 = quad_deriv(x + dt_dyn/2*k1, Fcmd, p);
        k3 = quad_deriv(x + dt_dyn/2*k2, Fcmd, p);
        k4 = quad_deriv(x + dt_dyn*k3,   Fcmd, p);
        x  = x + dt_dyn/6*(k1 + 2*k2 + 2*k3 + k4);
    end

    log.t(k)      = t;
    log.x(k,:)    = x';
    log.att(k,:)  = [att.phi att.theta att.psi];
    log.Fcmd(k,:) = Fcmd';
    log.spz(k)   = sp.z;
    log.spphi(k) = sp.phi;
    log.spthe(k) = sp.theta;
    log.sppsi(k) = sp.psi;
end

%% Kararlilik kontrolu
if any(~isfinite(log.x(:)))
    firstBad = find(~all(isfinite(log.x),2), 1, 'first');
    warning(['SIMULASYON KARARSIZ HALE GELDI (t = %.2f s civarinda NaN/Inf olustu).\n' ...
             'Gercekci modelde bu genelde asiri (Kp/Kd) kazanc + sensor gurultusu/gecikmesi ' ...
             'birlesiminden kaynaklanir. init_gains_real.m icindeki kazanclari dusurup tekrar deneyin.'], ...
             log.t(firstBad));
end

%% Grafikler: GERCEK (truth) aci ile MPU6050'den TAHMIN EDILEN aciyi karsilastir
figure('Name','Tutum Acilari: Gercek vs MPU6050 Tahmini');
subplot(3,1,1);
plot(log.t, rad2deg(log.x(:,7)), log.t, rad2deg(log.att(:,1)), log.t, rad2deg(log.spphi), '--');
ylabel('Roll \phi (deg)'); legend('Gercek','MPU6050 tahmini','Referans'); grid on;
subplot(3,1,2);
plot(log.t, rad2deg(log.x(:,8)), log.t, rad2deg(log.att(:,2)), log.t, rad2deg(log.spthe), '--');
ylabel('Pitch \theta (deg)'); grid on;
subplot(3,1,3);
plot(log.t, rad2deg(log.x(:,9)), log.t, rad2deg(log.att(:,3)), log.t, rad2deg(log.sppsi), '--');
ylabel('Yaw \psi (deg) - manyetometre yok, zamanla surukler'); xlabel('Zaman (s)'); grid on;

figure('Name','Motor Kuvvetleri (Gercekci)');
plot(log.t, log.Fcmd); xlabel('Zaman (s)'); ylabel('Motor Kuvveti (N)');
legend('M1','M2','M3','M4'); grid on;

%% Performans metrikleri (gercek aciya gore olculur, MPU6050 tahminine gore degil)
idxP1 = find(log.t>=6.0, 1, 'first'); idxP2 = find(log.t>=9.0, 1, 'first')-1;
mphi = calc_step_metrics(log.t(idxP1:idxP2), rad2deg(log.x(idxP1:idxP2,7)), 0, 10);

idxT1 = find(log.t>=9.0, 1, 'first'); idxT2 = find(log.t>=12.0, 1, 'first')-1;
mthe = calc_step_metrics(log.t(idxT1:idxT2), rad2deg(log.x(idxT1:idxT2,8)), 0, 10);

idxY1 = find(log.t>=12.0, 1, 'first'); idxY2 = find(log.t>=16.0, 1, 'first')-1;
mpsi = calc_step_metrics(log.t(idxY1:idxY2), rad2deg(log.x(idxY1:idxY2,9)), 0, 30);

fprintf('\n--- GERCEKCI (MPU6050 gurultu+filtre) PID Performans Metrikleri ---\n');
fprintf('%-14s %10s %14s %14s %12s\n','Eksen','Rise(s)','Overshoot(%)','Settling(s)','SS Hata');
print_metric('Roll (phi)',    mphi);
print_metric('Pitch (theta)', mthe);
print_metric('Yaw (psi)',     mpsi);


function sp = get_setpoint(t)
sp.x = 0; sp.y = 0;
if t < 1.0,      sp.z = 0;
else,            sp.z = 2.0;
end
if t < 6.0,      sp.phi = 0;
elseif t < 9.0,  sp.phi = deg2rad(10);
else,            sp.phi = 0;
end
if t < 9.0,      sp.theta = 0;
elseif t < 12.0, sp.theta = deg2rad(10);
else,            sp.theta = 0;
end
if t < 12.0,     sp.psi = 0;
elseif t < 16.0, sp.psi = deg2rad(30);
else,            sp.psi = 0;
end
end

function print_metric(name, m)
fprintf('%-14s %10.3f %14.2f %14.3f %12.4f\n', name, m.rise_time, m.overshoot_pct, m.settling_time, m.ss_error);
end
