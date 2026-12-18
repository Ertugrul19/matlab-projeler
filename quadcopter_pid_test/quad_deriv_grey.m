function dx = quad_deriv_grey(x, Fcmd, th)
% QUAD_DERIV_GREY  quad_deriv.m ile AYNI fizik; parametreler bir vektorden
% okunur, boylece grey-box sistem kimliklendirme (lsqnonlin / fmincon) ile
% oturtulabilir. Tek fizik kaynagi quad_deriv.m'de kalir.
%
%   th = [m  g  L  Ixx  Iyy  Izz  kyaw  Fmax  tau_motor  kd_trans]
%
% Ornek (roll ekseni atalet + motor gecikmesi oturt):
%   th0 = [p.m p.g p.L 0.012 0.012 0.024 0.02 p.Fmax 0.02 0.15];
%   cost = @(q) sim_error(q, logInput, logMeas);   % kendi hata fonksiyonunuz
%   thHat = lsqnonlin(@(v) resid(v), th0(idxFree), lb, ub);

p = struct('m',th(1), 'g',th(2), 'L',th(3), ...
           'Ixx',th(4), 'Iyy',th(5), 'Izz',th(6), ...
           'kyaw',th(7), 'Fmax',th(8), 'tau_motor',th(9), 'kd_trans',th(10));
dx = quad_deriv(x, Fcmd, p);
end
