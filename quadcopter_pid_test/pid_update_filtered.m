function [u, pidS] = pid_update_filtered(pidS, err, dt, uMin, uMax, fc)
% pid_update.m ile ayni, ama turev (D) terimi alcak gecis filtresinden
% gecirilir (kesim frekansi fc, Hz). Gercek MPU6050 gurultusu turev
% terimini dogrudan besleyip motorlari titretmesin diye gereklidir.
%
% DUZELTMELER (v2): ilk cagri turev sicramasi engellendi; anti-windup
% "clamping" (yalniz doyumdan cikaran yonde integre eder).

if nargin < 6, fc = 25; end
if ~isfield(pidS,'dFilt'), pidS.dFilt = 0; end

if ~isfield(pidS,'init') || ~pidS.init
    rawDeriv = 0;
    pidS.init = true;
else
    rawDeriv = (err - pidS.prevErr)/dt;
end

RC    = 1/(2*pi*fc);
alpha = dt/(dt+RC);
pidS.dFilt = pidS.dFilt + alpha*(rawDeriv - pidS.dFilt);

integTrial = pidS.integ + err*dt;
u = pidS.Kp*err + pidS.Ki*integTrial + pidS.Kd*pidS.dFilt;

if u > uMax
    u = uMax;
    if err <= 0, pidS.integ = integTrial; end
elseif u < uMin
    u = uMin;
    if err >= 0, pidS.integ = integTrial; end
else
    pidS.integ = integTrial;
end

pidS.prevErr = err;
end
