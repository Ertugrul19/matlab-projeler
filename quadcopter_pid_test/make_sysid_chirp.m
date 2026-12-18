function c = make_sysid_chirp(t, cfg)
% MAKE_SYSID_CHIRP  Sistem kimliklendirme icin lineer (dogrusal artan
% frekansli) chirp uyarim sinyali. Hem simulasyonda (run_sysid_sim.m) hem de
% STM32 firmware'inde AYNI matematikle uretilmelidir.
%
%   c = make_sysid_chirp(t)                 % varsayilan yapilandirma
%   c = make_sysid_chirp(t, cfg)
%
% cfg alanlari (hepsi opsiyonel):
%   .f0    baslangic frekansi (Hz)          [0.4]
%   .f1    bitis frekansi (Hz)              [60]
%   .Tseg  bir eksenin sweep suresi (s)     [10]
%   .guard eksen basi/sonu sessiz sure (s)  [0.3]
%   .amp   genlik (kullanan tarafin birimi) [1]
%   .nAx   ardisik eksen sayisi (1..3)      [3]
%
% Cikti:
%   c.val   skaler uyarim degeri (t aninda)
%   c.axis  aktif eksen (1=roll,2=pitch,3=yaw; 0=sessiz)
%   c.freq  o andaki anlik frekans (Hz)
%   c.active  logical

if nargin < 2, cfg = struct; end
d = struct('f0',0.4, 'f1',60, 'Tseg',10, 'guard',0.3, 'amp',1, 'nAx',3);
fn = fieldnames(d);
for i = 1:numel(fn)
    if ~isfield(cfg, fn{i}) || isempty(cfg.(fn{i})), cfg.(fn{i}) = d.(fn{i}); end
end

seg  = floor(t / cfg.Tseg);
tin  = t - seg*cfg.Tseg;
ax   = seg + 1;

c.axis = 0; c.val = 0; c.freq = 0; c.active = false;
if ax < 1 || ax > cfg.nAx, return; end
if tin < cfg.guard || tin > (cfg.Tseg - cfg.guard), c.axis = ax; return; end

tau   = tin - cfg.guard;
Tspan = cfg.Tseg - 2*cfg.guard;
krate = (cfg.f1 - cfg.f0) / Tspan;            % Hz/s
phase = 2*pi*(cfg.f0*tau + 0.5*krate*tau.^2);

c.axis   = ax;
c.freq   = cfg.f0 + krate*tau;
c.val    = cfg.amp * sin(phase);
c.active = true;
end
