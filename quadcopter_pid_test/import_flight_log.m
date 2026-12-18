function L = import_flight_log(csvPath, p)
% IMPORT_FLIGHT_LOG  ESP32/SD ucus logunu MATLAB'e alir, itki haritasini
% (motor komutu -> Newton) fit eder ve kimliklendirme icin hazir hale getirir.
%
%   L = import_flight_log('flight_001.csv')
%   L = import_flight_log('flight_001.csv', quad_params())
%
% Beklenen CSV sutunlari: bkz. LOG_FORMAT.md. Eksik sutunlara toleranslidir
% (yoksa NaN/0 ile doldurur).
%
% Cikti struct L:
%   L.t       (Nx1, s, sifirdan)           L.dt (Nx1, s)   L.Ts (skaler)
%   L.gyro    (Nx3, rad/s, filtreli)       L.gyro_raw (Nx3)
%   L.acc     (Nx3, m/s^2, ozgul kuvvet)
%   L.att     (Nx3, rad)  L.sp_ang (Nx3)   L.sp_rate (Nx3, rad/s)
%   L.mcmd    (Nx4, 0..1) L.erpm (Nx4)     L.vbat (Nx1, V)
%   L.kf      itki katsayisi   L.F (Nx4, Newton, motor basina)
%   L.u_roll / L.u_pitch  (Nx1, N*m)   L.u_yaw (Nx1, oransal)
%   L.tau_cmd (Nx3, N*m; logda varsa dogrudan, yoksa NaN)
%   L.sysid   (Nx1 logical)

if nargin < 2 || isempty(p), p = quad_params(); end

T  = readtable(csvPath);
n  = height(T);
vn = T.Properties.VariableNames;
has = @(c) all(ismember(lower(cellstr(c)), lower(vn)));
col = @(c) T{:, find(strcmpi(vn, c), 1)};

% --- zaman ---
if ~has('t_us'), error('import_flight_log:noTime','CSV''de t_us sutunu yok.'); end
L.t = double(col('t_us'))*1e-6;  L.t = L.t - L.t(1);
if has('dt_us'), L.dt = double(col('dt_us'))*1e-6;
else,            L.dt = [diff(L.t); median(diff(L.t))]; end
L.Ts = median(L.dt);

% --- sinyaller (eksikse doldur) ---
pack = @(names, def) local_pack(T, vn, names, def, n);
L.gyro     = pack({'gyro_x','gyro_y','gyro_z'},          nan(n,3));
L.gyro_raw = pack({'gyroraw_x','gyroraw_y','gyroraw_z'}, L.gyro);
L.acc      = pack({'acc_x','acc_y','acc_z'},             nan(n,3));
L.att      = pack({'att_phi','att_theta','att_psi'},     nan(n,3));
L.sp_ang   = pack({'sp_phi','sp_theta','sp_psi'},        nan(n,3));
L.sp_rate  = pack({'sp_p','sp_q','sp_r'},                nan(n,3));
L.mcmd     = pack({'m1','m2','m3','m4'},                 nan(n,4));
L.erpm     = pack({'erpm1','erpm2','erpm3','erpm4'},     zeros(n,4));
L.vbat     = local_pack(T, vn, {'vbat'}, nan(n,1), n);
L.sysid    = logical(local_pack(T, vn, {'sysid'}, zeros(n,1), n));

% --- itki haritasi:  F_i = kf * reg_i ,   sum_i F_i = m * acc_up ---
vnom = median(L.vbat(isfinite(L.vbat)));
if ~isfinite(vnom) || vnom <= 0, vnom = 1; L.vbat(:) = 1; end
L.vnom = vnom;

useRPM = any(L.erpm(:) > 0);
if useRPM
    reg = L.erpm.^2;                       % F ~ RPM^2  (gercek itki - motor gecikmesi ayrilir)
else
    reg = (L.vbat/vnom) .* L.mcmd.^2;      % F ~ komut^2 * (V/Vnom)  (komut -> itki, gecikme dahil)
end

accUp = L.acc(:,3);                        % ivmeolcer z  (ozgul kuvvet, yukari +)
ok = isfinite(accUp) & all(isfinite(reg),2);
if nnz(ok) > 50 && max(abs(accUp(ok))) > 0.5
    A = sum(reg(ok,:), 2);
    b = p.m * accUp(ok);
    L.kf = max((A \ b), eps);
else
    okr  = all(isfinite(reg),2);
    L.kf = p.m*p.g / max(mean(sum(reg(okr,:),2)), eps);   % hover dengesi: sum F = m g
    warning('import_flight_log:noAccel', ...
        'Guvenilir ivme yok; kf HOVER dengesinden kaba tahmin edildi (%.4g).', L.kf);
end
L.F = L.kf * reg;                          % Nx4, Newton

% --- kimliklendirme girdileri (quad_deriv.m tork isaretleriyle ayni) ---
La = p.L/sqrt(2);
L.u_roll  = La*( L.F(:,1) - L.F(:,2) - L.F(:,3) + L.F(:,4));
L.u_pitch = La*(-L.F(:,1) - L.F(:,2) + L.F(:,3) + L.F(:,4));
L.u_yaw   =     (-L.F(:,1) + L.F(:,2) - L.F(:,3) + L.F(:,4));   % * kyaw (bilinmiyor)

if has({'tau_x','tau_y','tau_z'})
    L.tau_cmd = [col('tau_x') col('tau_y') col('tau_z')];
else
    L.tau_cmd = nan(n,3);
end

fprintf(['Log yuklendi: %.1f s | %d ornek | Ts=%.4f s (%.0f Hz)\n' ...
         '  kf=%.4g (%s)  Vnom=%.2f V  sysid=%%%.0f\n'], ...
        L.t(end), n, L.Ts, 1/L.Ts, L.kf, ternary(useRPM,'eRPM^2','komut^2'), vnom, 100*mean(L.sysid));
end

% ================= yardimcilar =================
function M = local_pack(T, vn, names, def, n)
idx = zeros(1,numel(names));
for i = 1:numel(names)
    j = find(strcmpi(vn, names{i}), 1);
    if isempty(j), M = def; return; end
    idx(i) = j;
end
M = zeros(n, numel(names));
for i = 1:numel(names), M(:,i) = double(T{:, idx(i)}); end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
