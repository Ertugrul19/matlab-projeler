function R = identify_rate_plant(L, axis, doPlot)
% IDENTIFY_RATE_PLANT  Bir eksen icin ic hiz (rate) dongusu plant modelini
% ucus logundan cikarir.
%
%   R = identify_rate_plant(L, 'roll')          % L = import_flight_log(...)
%   R = identify_rate_plant(L, 'pitch', true)   % + dogrulama grafigi
%
% Model yapisi (rijit govde integratoru + motor/ESC 1. derece gecikmesi):
%       p(s) / u(s)  =  1 / ( Ixx * s * (tau*s + 1) )   ,  saf gecikme e^{-Td s}
%   u : tork komutu (N*m)   ,  p : aci hizi (rad/s)
%
% Cikti R:
%   R.G      : tf  (u -> aci hizi) - pidtune icin dogrudan kullanilir
%   R.Ixx    : atalet (roll/pitch). Yaw'da Izz/kyaw birlesik oldugu icin R.Ixx
%              "Izz/kyaw" olarak yorumlanir (u_yaw oransal verildi).
%   R.tau    : motor+ESC zaman sabiti (s)
%   R.delay  : saf gecikme (s)
%   R.fit    : dogrulama uyumu (%), NRMSE tabanli
%   R.method : 'tfest' | 'lsq'

if nargin < 3, doPlot = false; end

switch lower(axis)
    case 'roll',  u = L.u_roll;  y = L.gyro(:,1);
    case 'pitch', u = L.u_pitch; y = L.gyro(:,2);
    case 'yaw',   u = L.u_yaw;   y = L.gyro(:,3);
    otherwise, error('axis: roll | pitch | yaw');
end
Ts = L.Ts;

% uyarim penceresi varsa sadece onu kullan
sel = true(size(u));
if isfield(L,'sysid') && any(L.sysid), sel = L.sysid; end
u = u(sel); y = y(sel);
good = isfinite(u) & isfinite(y);
u = u(good); y = y(good);
u = u - mean(u);  y = y - mean(y);

N  = numel(u);
if N < 200, warning('identify_rate_plant:shortData','Cok az ornek (%d).', N); end
ie = 1:floor(N/2);  iv = floor(N/2)+1:N;

hasIdent = exist('tfest','file') == 2 && exist('iddata','file') == 2;

if hasIdent
    ze = iddata(y(ie), u(ie), Ts);
    zv = iddata(y(iv), u(iv), Ts);
    nd = 0;
    try, nd = max(0, round(delayest(ze))); catch, end
    G  = tfest(ze, 2, 0, nd*Ts);                 % 2 kutup, 0 sifir, sabit gecikme
    [~, fit] = compare(zv, G);
    [num, den] = tfdata(G, 'v');
    a1 = den(2)/den(1);                          % ~ 1/tau
    K  = num(end)/den(1);                        % ~ 1/(Ixx*tau)
    R.method = 'tfest';
    R.G      = G;
    R.tau    = 1/max(a1, eps);
    R.Ixx    = 1/max(K*R.tau, eps);
    R.delay  = nd*Ts;
    R.fit    = fit;
else
    warning('identify_rate_plant:noToolbox', ...
        'System Identification Toolbox yok -> en kucuk kareler kaba tahmin.');
    ydot = gradient(y, Ts);
    Ixx  = (ydot(ie).'*ydot(ie)) \ (ydot(ie).'*u(ie));   % Ixx*ydot ~ u
    tau  = local_fit_tau(u(ie), y(ie), Ts, Ixx);
    R.method = 'lsq';
    R.Ixx    = max(Ixx, eps);
    R.tau    = tau;
    R.delay  = 0;
    R.G      = tf(1/R.Ixx, [R.tau 1 0]);
    tv  = (0:numel(iv)-1).'*Ts;
    yh  = lsim(R.G, u(iv), tv);
    R.fit = 100*(1 - norm(y(iv)-yh)/norm(y(iv)-mean(y(iv))));
end

% makullik uyarilari
if R.tau < 2e-3 || R.tau > 0.2
    warning('identify_rate_plant:tau','tau = %.4f s makul araligin (2-200 ms) disinda.', R.tau);
end
if R.Ixx <= 0
    warning('identify_rate_plant:Ixx','Ixx <= 0 cikti - uyarim yetersiz olabilir.');
end

fprintf('[%-5s | %-5s] Ixx=%.5g  tau=%.4f s  delay=%.4f s  fit=%.1f%%\n', ...
        axis, R.method, R.Ixx, R.tau, R.delay, R.fit);

if doPlot
    figure('Name', sprintf('identify_rate_plant: %s', axis));
    tv = (0:numel(iv)-1).'*Ts;
    yh = lsim(R.G, u(iv)-mean(u(iv)), tv) + mean(y(iv));
    plot(tv, y(iv), 'b', tv, yh, 'r--', 'LineWidth', 1.1); grid on;
    xlabel('Zaman (s)'); ylabel([axis ' hiz (rad/s)']);
    legend('Olculen (dogrulama)', sprintf('Model (%s), fit %.1f%%', R.method, R.fit));
    title(sprintf('Ixx=%.4g   tau=%.1f ms   delay=%.1f ms', R.Ixx, 1e3*R.tau, 1e3*R.delay));
end
end

function tau = local_fit_tau(u, y, Ts, Ixx)
tv = (0:numel(u)-1).'*Ts;
best = 0.02; bestErr = inf;
for tg = 0.004:0.002:0.08
    G  = tf(1/Ixx, [tg 1 0]);
    yh = lsim(G, u, tv);
    e  = norm(y - yh);
    if e < bestErr, bestErr = e; best = tg; end
end
tau = best;
end
