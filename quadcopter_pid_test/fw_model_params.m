function fw = fw_model_params()
% FW_MODEL_PARAMS  dron/Core firmware sabitlerinin MATLAB kopyasi.
% Kaynaklar: main.c (CONTROL_LOOP_PERIOD_MS, IMU_Filter_Init),
%            motor_control.h (us sinirlari), rc_input.h (setpoint olcekleri).

% --- kontrol dongusu ---
fw.loop_hz   = 100;            % CONTROL_LOOP_PERIOD_MS = 10U
fw.dt        = 1/fw.loop_hz;

% --- motor / ESC us sinirlari (motor_control.h) ---
fw.us_idle    = 1175;          % MOTOR_CONTROL_IDLE_US
fw.us_out_max = 2000;          % MOTOR_CONTROL_OUTPUT_MAX_US
fw.us_thr_max = 1850;          % MOTOR_CONTROL_THROTTLE_MAX_US (2000 - 150)
fw.corr_limit = 150;           % MOTOR_CONTROL_CORRECTION_LIMIT_US (roll/pitch/yaw mix clamp)

% --- IMU complementary filtre: IMU_Filter_Init(&imu_filter, 20.0f, 30.0f, 0.5f) ---
fw.accel_cut_hz = 20;          % ivme LPF kesim (Hz)
fw.gyro_cut_hz  = 30;          % gyro LPF kesim (Hz) -- D terimini besleyen sinyal
fw.comp_tau_s   = 0.5;         % complementary zaman sabiti (s)

% --- RC setpoint olcekleri (rc_input.h) ---
fw.roll_max_deg  = 10;         % RC_INPUT_ROLL_MAX_DEG
fw.pitch_max_deg = 10;
fw.yaw_max_dps   = 30;         % RC_INPUT_YAW_MAX_DPS

% --- us -> TEK MOTOR itkisi haritasi (KABA TAHMIN) ------------------------
% A2212 1000KV + 1045/1047 pervane, 3S. F(us) = Fmax*((us-us0)/(ref-us0))^exp
% !!! Statik itki testi ile guncelleyin (bir motoru bagli tutup us supurun,
%     tartida gram olcun). ESP32/SD logu varsa import_flight_log daha iyisini verir.
% A2212 1000KV + 10x4.7 (1047) pervane, 3S -> motor basina ~800 gf statik itki
% (10" pervane bu motor icin AGIR yuk; ~700-900 gf araligi). TWR ~3.3.
fw.F_motor_max = 7.85;         % N  (~800 gf) tam gazda tek motor  << STATIK ITKI TESTIYLE DOGRULA
fw.us_thrust0  = 1100;         % itkinin fiilen basladigi us
fw.us_ref_max  = 2000;         % referans ust us
fw.thrust_exp  = 2.0;          % itki ~ devir^2 ~ (us)^2 kabaca
end
