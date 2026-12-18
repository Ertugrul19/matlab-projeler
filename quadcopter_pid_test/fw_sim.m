function out = fw_sim(gains, opt)
% FW_SIM  dron/Core firmware'inin KAPALI DEVRE simulasyonu (fonksiyon surumu).
%   out = fw_sim(fw_gains_current())
%   out = fw_sim(fw_gains_tuned(), struct('plot',true,'verbose',true))
%
% gains : fw_gains_*  ciktisi  (alanlar: roll, pitch, yaw  -> fw_pid_new struct'lari)
% opt   : .plot (false) .verbose (true) .Tend (12) .rng (3)
%         .Fmotor_max .Ixx  -> verilirse fw_model_params / quad_params ustune yazar
%
% out   : .roll .pitch .yawrate .t .mus .mix  (zaman serileri)
%         .mR .mP .mY  (calc_step_metrics)  .ring (roll basamak sonrasi salinim, deg)
%         .stable (logical)  .us_hover .kslope

if nargin < 2, opt = struct; end
gv = @(f,d) (isfield(opt,f) && ~isempty(opt.(f))) * 1;
Tend  = 12;    if gv('Tend',0),  Tend  = opt.Tend;  end
rngsd = 3;     if gv('rng',0),   rngsd = opt.rng;   end
doPlot   = gv('plot',0)    && opt.plot;
verbose  = ~gv('verbose',0) || opt.verbose;

rng(rngsd);
p  = quad_params();
fw = fw_model_params();
if gv('Fmotor_max',0), fw.F_motor_max = opt.Fmotor_max; end
if gv('Ixx',0), p.Ixx = opt.Ixx; p.Iyy = opt.Ixx; end
g = gains;

ns.gyro = 0.7; ns.acc = 0.30;
if gv('ns_gyro',0), ns.gyro = opt.ns_gyro; end
if gv('ns_acc',0),  ns.acc  = opt.ns_acc;  end

dt = fw.dt;  N = round(Tend/dt);
dt_dyn = 1e-3;  nsub = round(dt/dt_dyn);

usToF = @(us) fw.F_motor_max .* ...
    (max(us - fw.us_thrust0,0) ./ (fw.us_ref_max - fw.us_thrust0)).^fw.thrust_exp;
us_hover = fw.us_thrust0 + (fw.us_ref_max - fw.us_thrust0) * ...
    (p.m*p.g/(4*fw.F_motor_max))^(1/fw.thrust_exp);
kslope = fw.F_motor_max*fw.thrust_exp*(us_hover - fw.us_thrust0) / ...
    (fw.us_ref_max - fw.us_thrust0)^2;

x = zeros(16,1);  x(13:16) = usToF(us_hover);
f = struct('roll_deg',0,'pitch_deg',0,'gyro_x_dps',0,'gyro_y_dps',0);
if isfield(p,'ctrl_delay_s'), dSteps = max(0,round(p.ctrl_delay_s/dt)); else, dSteps = 0; end
FcmdBuf = repmat(x(13:16),1,dSteps+1);

t = zeros(N,1); roll = zeros(N,1); pitch = zeros(N,1); yawrate = zeros(N,1);
sp3 = zeros(N,3); mix = zeros(N,3); mus = zeros(N,4);

for k = 1:N
    tk = (k-1)*dt;
    sp = local_sp(tk);

    f = fw_imu_filter(f, rad2deg(x(7)), rad2deg(x(8)), ...
                      rad2deg(x(10)), rad2deg(x(11)), dt, fw, ns);
    yaw_meas = rad2deg(x(12)) + ns.gyro*randn();

    g.roll  = fw_pid_update(g.roll,  sp.roll,  f.roll_deg,  f.gyro_x_dps, dt);
    g.pitch = fw_pid_update(g.pitch, sp.pitch, f.pitch_deg, f.gyro_y_dps, dt);
    g.yaw   = fw_pid_update(g.yaw,   sp.yaw,   yaw_meas,    0.0,          dt);

    rm = max(min(g.roll.output,  fw.corr_limit), -fw.corr_limit);
    pm = max(min(g.pitch.output, fw.corr_limit), -fw.corr_limit);
    ym = max(min(g.yaw.output,   fw.corr_limit), -fw.corr_limit);

    base = us_hover;  ys = -ym;   % sim-only yaw isaret koprusu
    m_fw = [ base + rm + pm - ys;
             base - rm + pm + ys;
             base + rm - pm + ys;
             base - rm - pm - ys ];
    m_fw = min(max(m_fw, fw.us_idle), fw.us_out_max);

    Fc = usToF(m_fw);  Fc = Fc([3 4 2 1]);
    FcmdBuf = [FcmdBuf(:,2:end), Fc];
    Fa = FcmdBuf(:,1);

    for j = 1:nsub
        k1 = quad_deriv(x,               Fa, p);
        k2 = quad_deriv(x + dt_dyn/2*k1, Fa, p);
        k3 = quad_deriv(x + dt_dyn/2*k2, Fa, p);
        k4 = quad_deriv(x + dt_dyn*k3,   Fa, p);
        x  = x + dt_dyn/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    if ~all(isfinite(x)), N = k; break; end

    t(k)=tk; roll(k)=rad2deg(x(7)); pitch(k)=rad2deg(x(8)); yawrate(k)=rad2deg(x(12));
    sp3(k,:)=[sp.roll sp.pitch sp.yaw]; mix(k,:)=[rm pm ym]; mus(k,:)=m_fw.';
end

t=t(1:N); roll=roll(1:N); pitch=pitch(1:N); yawrate=yawrate(1:N);
sp3=sp3(1:N,:); mix=mix(1:N,:); mus=mus(1:N,:);

out.t=t; out.roll=roll; out.pitch=pitch; out.yawrate=yawrate;
out.sp=sp3; out.mix=mix; out.mus=mus;
out.us_hover=us_hover; out.kslope=kslope;
out.stable = all(isfinite([roll;pitch;yawrate])) && max(abs(roll))<90 && max(abs(pitch))<90;

iR = t>=1 & t<4;  iP = t>=5 & t<8;  iY = t>=9 & t<11;
out.mR = calc_step_metrics(t(iR), roll(iR),  0, 8);
out.mP = calc_step_metrics(t(iP), pitch(iP), 0, 8);
out.mY = calc_step_metrics(t(iY), yawrate(iY), 0, 40);
% kalici salinim = yukselme bittikten sonra setpoint'ten sapma tepe degeri
seg = roll(t>=2.5 & t<3.9);  out.ring = iff(isempty(seg),NaN,max(abs(seg-8)));

if verbose
    fprintf('Kp/Ki/Kd roll = %.2f/%.2f/%.2f | us_hover=%.0f kslope=%.4g | stable=%d\n', ...
        g.roll.kp, g.roll.ki, g.roll.kd, us_hover, kslope, out.stable);
    fprintf('  Roll : rise %.3f s  OS %.1f%%  settle %.3f s  ss %.2f  ring %.2f deg\n', ...
        out.mR.rise_time, out.mR.overshoot_pct, out.mR.settling_time, out.mR.ss_error, out.ring);
    fprintf('  Pitch: rise %.3f s  OS %.1f%%  settle %.3f s  ss %.2f\n', ...
        out.mP.rise_time, out.mP.overshoot_pct, out.mP.settling_time, out.mP.ss_error);
    fprintf('  YawR : rise %.3f s  OS %.1f%%  settle %.3f s  ss %.2f\n', ...
        out.mY.rise_time, out.mY.overshoot_pct, out.mY.settling_time, out.mY.ss_error);
end

if doPlot
    figure('Name','fw\_sim tutum');
    subplot(3,1,1); plot(t,roll,'b',t,sp3(:,1),'k--'); grid on; ylabel('Roll (deg)');
    title(sprintf('Kp=%.2f Ki=%.2f Kd=%.2f  us_{hover}=%.0f',g.roll.kp,g.roll.ki,g.roll.kd,us_hover));
    subplot(3,1,2); plot(t,pitch,'b',t,sp3(:,2),'k--'); grid on; ylabel('Pitch (deg)');
    subplot(3,1,3); plot(t,yawrate,'b',t,sp3(:,3),'k--'); grid on;
    ylabel('Yaw rate (dps)'); xlabel('t (s)');
    figure('Name','fw\_sim motor us');
    subplot(2,1,1); plot(t,mus); grid on; ylabel('motor us'); legend M1 M2 M3 M4;
    subplot(2,1,2); plot(t,mix); grid on; ylabel('mix us'); xlabel('t (s)'); legend roll pitch yaw;
end
end

% ---------------- yerel ----------------
function sp = local_sp(t)
sp.roll = 0; sp.pitch = 0; sp.yaw = 0;
if t>=1 && t<4,  sp.roll  = 8;  end
if t>=5 && t<8,  sp.pitch = 8;  end
if t>=9 && t<11, sp.yaw   = 40; end
end

function v = iff(c,a,b), if c, v=a; else, v=b; end, end
