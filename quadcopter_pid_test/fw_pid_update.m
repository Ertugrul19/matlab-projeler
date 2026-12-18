function s = fw_pid_update(s, setpoint, measurement, measurement_rate, dt)
% FW_PID_UPDATE  dron/Core/Src/pid_controller.c -> PID_Controller_Update
% fonksiyonunun BIREBIR MATLAB kopyasi.
%
%  - D terimi hatadan degil OLCUM HIZINDAN alinir  (d_term = -kd*measurement_rate):
%    setpoint sicradiginda derivative kick olmaz.
%  - Anti-windup "clamping": cikis doyumda VE hata ayni yonde ise integral
%    dondurulur.
%  - ki == 0 iken integral tamamen sifirlanir (masa testinde gizli birikim yok).
%  - dt <= 0 veya dt > 0.1 ise cikis degismeden korunur.

if (dt <= 0) || (dt > 0.1)
    return;
end

s.setpoint = setpoint;
s.measurement = measurement;
s.error = setpoint - measurement;
s.p_term = s.kp * s.error;
s.d_term = -s.kd * measurement_rate;

if s.ki == 0
    s.integral = 0;
    cand_integral = 0;
else
    cand_integral = s.integral + (s.error * dt);
    cand_integral = max(min(cand_integral, s.integral_limit), -s.integral_limit);
end
cand_i_term = s.ki * cand_integral;
cand_output = s.p_term + cand_i_term + s.d_term;

sat_further = ((cand_output >  s.output_limit) && (s.error > 0)) || ...
              ((cand_output < -s.output_limit) && (s.error < 0));
if ~sat_further
    s.integral = cand_integral;
end

s.i_term = s.ki * s.integral;
s.output = max(min(s.p_term + s.i_term + s.d_term, s.output_limit), -s.output_limit);
end
