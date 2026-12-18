function p = quad_params()
% Quadcopter fiziksel parametreleri (kucuk/orta boy quad, X konfigurasyonu)
p.m   = 1.2;     % kg, toplam kutle
p.g   = 9.81;    % m/s^2
p.L   = 0.25;    % m, merkezden motora kol uzunlugu
p.Ixx = 0.0123;  % kg*m^2
p.Iyy = 0.0123;
p.Izz = 0.0224;
p.kyaw      = 0.02;  % yaw reaksiyon-tork katsayisi (N*m / N)
p.Fmax      = 8.0;   % N, motor basina maksimum itki
p.tau_motor = 0.02;  % s, motor birinci derece gecikme sabiti
p.kd_trans  = 0.15;  % N*s/m, dogrusal hava surtunmesi
end
