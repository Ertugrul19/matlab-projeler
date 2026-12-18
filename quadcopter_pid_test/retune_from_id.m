function g = retune_from_id(Rroll, Rpitch, Ryaw, opt)
% RETUNE_FROM_ID  Kimliklenmis plant modellerinden ic hiz (rate) ve dis aci
% PID kazanclarini tasarlar ve init_gains_identified.m dosyasina yazar.
%
%   R* : identify_rate_plant ciktilari (roll / pitch / yaw)
%   opt.wc_rate : hedef rate-loop kazanc frekansi (rad/s). Bos ise gecikmeden
%                 guvenli bir deger secilir.
%   opt.wc_ang  : hedef aci-loop kazanc frekansi (rad/s). Bos ise wc_rate/4.
%   opt.PM      : hedef faz payi (deg), varsayilan 55.
%
% Sonra:  run_quad_pid_test_real.m icinde  init_gains_real  ->  init_gains_identified
% yapip dogrulayin; ayni basamak profilini gercek dronda ucup ust uste koyun.

if nargin < 4, opt = struct; end
if ~isfield(opt,'PM'),      opt.PM = 55;       end
if ~isfield(opt,'wc_rate'), opt.wc_rate = [];  end
if ~isfield(opt,'wc_ang'),  opt.wc_ang  = [];  end
if exist('pidtune','file') ~= 2
    error('retune_from_id:noCST', 'Control System Toolbox (pidtune) gerekli.');
end

g = init_gains_real();     % iskelet: irtifa kazanci vs. korunur, rate + aci ust yazilir
name  = {'roll','pitch','yaw'};
rateF = {'p','q','r'};
angF  = {'phi','theta','psi'};
R     = {Rroll, Rpitch, Ryaw};
TfAll = zeros(1,3);

for i = 1:3
    Ri = R{i};

    wc = opt.wc_rate;
    if isempty(wc)
        if isfield(Ri,'delay') && Ri.delay > 0
            wc = deg2rad(45) / Ri.delay / 3;      % gecikmenin ~45 der faz yedigi frekansin ~1/3'u
        else
            wc = 2*pi*12;
        end
        wc = min(max(wc, 2*pi*4), 2*pi*35);
    end

    Crate = pidtune(Ri.G, 'PIDF', wc, pidtuneOptions('PhaseMargin', opt.PM));
    [Kp, Ki, Kd, Tf] = piddata(Crate);
    rf = g.(rateF{i});
    rf.Kp = Kp; rf.Ki = Ki; rf.Kd = Kd;
    rf.integ = 0; rf.prevErr = 0; rf.dFilt = 0; rf.init = false;
    g.(rateF{i}) = rf;
    TfAll(i) = Tf;

    % dis aci dongusu: rate loop kapaliyken  G_ang = (1/s) * T_rate
    Trate = feedback(Crate*Ri.G, 1);
    Gang  = Trate * tf(1, [1 0]);
    wa = opt.wc_ang; if isempty(wa), wa = wc/4; end
    Cang = pidtune(Gang, 'PID', wa, pidtuneOptions('PhaseMargin', max(opt.PM, 60)));
    [aKp, aKi, aKd] = piddata(Cang);
    af = g.(angF{i});
    af.Kp = aKp; af.Ki = aKi; af.Kd = aKd;
    af.integ = 0; af.prevErr = 0; if isfield(af,'dFilt'), af.dFilt = 0; end
    af.init = false;
    g.(angF{i}) = af;

    fprintf(['[%-5s] rate: Kp=%.4g Ki=%.4g Kd=%.4g  (Dfilt ~ %.0f Hz)\n' ...
             '        aci : Kp=%.4g Ki=%.4g Kd=%.4g   | wc_rate=%.1f Hz, wc_ang=%.1f Hz\n'], ...
            name{i}, Kp, Ki, Kd, 1/(2*pi*max(Tf,eps)), aKp, aKi, aKd, wc/(2*pi), wa/(2*pi));
end

dfHz = 1/(2*pi*max(mean(TfAll(TfAll>0)), eps));
fprintf('\nONERI: mpu6050_model.m -> s.dFilterHz ~= %.0f Hz  (turev filtre kesim frekansi)\n', dfHz);

outPath = fullfile(fileparts(mfilename('fullpath')), 'init_gains_identified.m');
local_write_gains(g, outPath, dfHz);
fprintf('YAZILDI: %s\n', outPath);
end

% ---------------------------------------------------------------
function local_write_gains(g, path, dfHz)
fid = fopen(path, 'w');
fprintf(fid, 'function g = init_gains_identified()\n');
try, stamp = char(datetime('now')); catch, stamp = datestr(now); end %#ok<TNOW1,DATST>
fprintf(fid, '%% OTOMATIK URETILDI - retune_from_id.m  (%s)\n', stamp);
fprintf(fid, '%% Onerilen turev filtre kesim: mpu6050_model.m -> s.dFilterHz ~= %.0f Hz\n', dfHz);
fprintf(fid, 'mkpid = @(Kp,Ki,Kd) struct(''Kp'',Kp,''Ki'',Ki,''Kd'',Kd,''integ'',0,''prevErr'',0,''dFilt'',0,''init'',false);\n');
fld = {'z','x','y','phi','theta','psi','p','q','r'};
for i = 1:numel(fld)
    if isfield(g, fld{i})
        s = g.(fld{i});
        fprintf(fid, 'g.%-6s = mkpid(%.6g, %.6g, %.6g);\n', fld{i}, s.Kp, s.Ki, s.Kd);
    end
end
fprintf(fid, 'end\n');
fclose(fid);
end
