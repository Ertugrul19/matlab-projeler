function f = fw_imu_filter(f, roll_true_deg, pitch_true_deg, gx_raw_dps, gy_raw_dps, dt, fw, ns)
% FW_IMU_FILTER  dron/Core/Src/imu_filter.c -> IMU_Filter_Update davranisinin
% SADELESTIRILMIS kopyasi.
%
% AMAC: PID ayarini SINIRLAYAN dinamigi yeniden uretmek --
%   (1) gyro LPF gecikmesi (D terimini besler),
%   (2) complementary filtre gecikmesi (P terimini besler),
%   (3) sensor gurultusu.
% Eksen isaret kablolamasi (gyro y/z negasyonu, atan2 ekseni) MODELLENMEZ;
% ayar sonucunu degistirmez.
%
% f  : durum. Ilk cagriya  struct('roll_deg',0,'pitch_deg',0,'gyro_x_dps',0,'gyro_y_dps',0)
% ns : gurultu std'leri.  ns.gyro (dps, HAM gyro), ns.acc (deg, ivme-tabanli aci)

a_gyr = dt / (1/(2*pi*fw.gyro_cut_hz) + dt);          % IMU_Filter_LowPassAlpha

gx = gx_raw_dps + ns.gyro*randn();
gy = gy_raw_dps + ns.gyro*randn();
f.gyro_x_dps = f.gyro_x_dps + a_gyr*(gx - f.gyro_x_dps);
f.gyro_y_dps = f.gyro_y_dps + a_gyr*(gy - f.gyro_y_dps);

acc_roll  = roll_true_deg  + ns.acc*randn();          % linear-accel bozunumu ihmal
acc_pitch = pitch_true_deg + ns.acc*randn();

ca = fw.comp_tau_s / (fw.comp_tau_s + dt);            % complementary_alpha
roll_pred  = f.roll_deg  + f.gyro_x_dps*dt;
pitch_pred = f.pitch_deg + f.gyro_y_dps*dt;
f.roll_deg  = roll_pred  + (1 - ca)*(acc_roll  - roll_pred);
f.pitch_deg = pitch_pred + (1 - ca)*(acc_pitch - pitch_pred);
end
