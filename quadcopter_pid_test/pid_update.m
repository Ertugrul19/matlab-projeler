function [u, pidS] = pid_update(pidS, err, dt, uMin, uMax)
% Genel amacli tek eksen PID adimi. pidS integrator/prevErr durumunu tasir.
%
% DUZELTMELER (v2):
%  - Ilk cagride turev sicramasi (prevErr=0 iken deriv = err/dt) engellenir.
%  - Anti-windup: "clamping" - cikis doyumdayken integrali yalnizca
%    doyumdan CIKARAN yonde biriktirir (eski surum her sarti geri aliyordu).

if ~isfield(pidS,'init') || ~pidS.init
    deriv = 0;
    pidS.init = true;
else
    deriv = (err - pidS.prevErr)/dt;
end

integTrial = pidS.integ + err*dt;
u = pidS.Kp*err + pidS.Ki*integTrial + pidS.Kd*deriv;

if u > uMax
    u = uMax;
    if err <= 0, pidS.integ = integTrial; end   % yalniz geri getiren yonde integre et
elseif u < uMin
    u = uMin;
    if err >= 0, pidS.integ = integTrial; end
else
    pidS.integ = integTrial;
end

pidS.prevErr = err;
end
