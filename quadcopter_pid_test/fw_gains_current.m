function g = fw_gains_current()
% FW_GAINS_CURRENT  dron/Core/Src/main.c  satir 656-661'deki MEVCUT kazanclar.
%   PID_Controller_Init(&roll_pid,      2.8, 0.0, 0.0, 50.0, 150);
%   PID_Controller_Init(&pitch_pid,     2.8, 0.0, 0.0, 50.0, 150);
%   PID_Controller_Init(&yaw_rate_pid,  1.0, 0.0, 0.0, 20.0,  25);
% Yorum satiri: "Baslangic kazanclari; henuz ayarlanmadi." -> sadece P var,
% D (sonumleme) ve I yok.  run_fw_sim ile calistirinca ~1.3 Hz salinim beklenir.
g.roll  = fw_pid_new(2.8, 0.0, 0.0, 50.0, 150.0);
g.pitch = fw_pid_new(2.8, 0.0, 0.0, 50.0, 150.0);
g.yaw   = fw_pid_new(1.0, 0.0, 0.0, 20.0,  25.0);
end
