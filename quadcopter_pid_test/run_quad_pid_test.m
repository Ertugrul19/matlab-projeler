%% run_quad_pid_test.m
% Quadcopter PID test simulasyonu. Bu dosyayi calistirin (F5 / Run).
% Kazanclari degistirmek icin init_gains.m dosyasini duzenleyin.
clear; clc; close all;

p     = quad_params();
gains = init_gains();

usePosCtrl = false;   % false: dogrudan aci basamak testi (PID ayari icin onerilir)
                       % true : x,y,z konum-tutma (position hold) ucus testi

dt_ctrl = 0.005;   % 200 Hz kontrol dongusu
dt_dyn  = 0.001;   % dinamik entegrasyon adimi (RK4)
Tend    = 20;
N       = round(Tend/dt_ctrl);
nsub    = round(dt_ctrl/dt_dyn);

x = zeros(16,1);
x(13:16) = p.m*p.g/4;   % motorlari hover itkisinde baslat

% --- kontrol -> tahrik SAF gecikmesi (sensor okuma + hesap + ESC guncelleme) ---
if isfield(p,'ctrl_delay_s'), dSteps = max(0, round(p.ctrl_delay_s/dt_ctrl)); else, dSteps = 0; end
FcmdBuf = repmat(x(13:16), 1, dSteps+1);   % FIFO: en eski sutun uygulanir

log.t    = zeros(N,1);
log.x    = zeros(N,16);
log.Fcmd = zeros(N,4);
log.spz   = zeros(N,1);
log.spphi = zeros(N,1);
log.spthe = zeros(N,1);
log.sppsi = zeros(N,1);

for k = 1:N
    t  = (k-1)*dt_ctrl;
    sp = get_setpoint(t);

    [FcmdNew, gains] = quad_controller(x, sp, gains, dt_ctrl, p, usePosCtrl);
    FcmdBuf = [FcmdBuf(:,2:end), FcmdNew];
    Fcmd    = FcmdBuf(:,1);   % dSteps kadar geciktirilmis komut uygulanir

    for s = 1:nsub
        k1 = quad_deriv(x,               Fcmd, p);
        k2 = quad_deriv(x + dt_dyn/2*k1, Fcmd, p);
        k3 = quad_deriv(x + dt_dyn/2*k2, Fcmd, p);
        k4 = quad_deriv(x + dt_dyn*k3,   Fcmd, p);
        x  = x + dt_dyn/6*(k1 + 2*k2 + 2*k3 + k4);
    end

    log.t(k)    = t;
    log.x(k,:)  = x';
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
             'Muhtemel nedenler: quad_params.m''deki bir deger gercekci degil ' ...
             '(orn kol uzunlugu cok kucuk/buyuk), ya da PID kazanclari (init_gains.m) bu ' ...
             'parametreler icin cok agresif. Grafikler/animasyon anlamli olmayacaktir.'], ...
             log.t(firstBad));
end

%% Grafikler
figure('Name','Konum (Position)');
subplot(3,1,1); plot(log.t, log.x(:,1)); ylabel('x (m)'); grid on;
subplot(3,1,2); plot(log.t, log.x(:,2)); ylabel('y (m)'); grid on;
subplot(3,1,3); plot(log.t, log.x(:,3), log.t, log.spz, '--');
ylabel('z (m)'); xlabel('Zaman (s)'); legend('Gercek','Referans'); grid on;

figure('Name','Tutum Acilari (Attitude)');
subplot(3,1,1); plot(log.t, rad2deg(log.x(:,7)), log.t, rad2deg(log.spphi), '--');
ylabel('Roll \phi (deg)'); legend('Gercek','Referans'); grid on;
subplot(3,1,2); plot(log.t, rad2deg(log.x(:,8)), log.t, rad2deg(log.spthe), '--');
ylabel('Pitch \theta (deg)'); grid on;
subplot(3,1,3); plot(log.t, rad2deg(log.x(:,9)), log.t, rad2deg(log.sppsi), '--');
ylabel('Yaw \psi (deg)'); xlabel('Zaman (s)'); grid on;

figure('Name','Motor Kuvvetleri');
plot(log.t, log.Fcmd); xlabel('Zaman (s)'); ylabel('Motor Kuvveti (N)');
legend('M1','M2','M3','M4'); grid on;

%% Performans metrikleri (basamak testleri)
idxZ1 = find(log.t>=1.0, 1, 'first');
idxZ2 = find(log.t>=6.0, 1, 'first')-1;
mz = calc_step_metrics(log.t(idxZ1:idxZ2), log.x(idxZ1:idxZ2,3), 0, 2.0);

idxP1 = find(log.t>=6.0, 1, 'first'); idxP2 = find(log.t>=9.0, 1, 'first')-1;
mphi = calc_step_metrics(log.t(idxP1:idxP2), rad2deg(log.x(idxP1:idxP2,7)), 0, 10);

idxT1 = find(log.t>=9.0, 1, 'first'); idxT2 = find(log.t>=12.0, 1, 'first')-1;
mthe = calc_step_metrics(log.t(idxT1:idxT2), rad2deg(log.x(idxT1:idxT2,8)), 0, 10);

idxY1 = find(log.t>=12.0, 1, 'first'); idxY2 = find(log.t>=16.0, 1, 'first')-1;
mpsi = calc_step_metrics(log.t(idxY1:idxY2), rad2deg(log.x(idxY1:idxY2,9)), 0, 30);

fprintf('\n--- PID Performans Metrikleri ---\n');
fprintf('%-14s %10s %14s %14s %12s\n','Eksen','Rise(s)','Overshoot(%)','Settling(s)','SS Hata');
print_metric('Irtifa (z)',    mz);
print_metric('Roll (phi)',    mphi);
print_metric('Pitch (theta)', mthe);
print_metric('Yaw (psi)',     mpsi);


function sp = get_setpoint(t)
% Zamanla degisen referans (setpoint) programi: her eksen sirayla test edilir.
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
