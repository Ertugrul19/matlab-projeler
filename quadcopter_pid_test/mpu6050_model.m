function s = mpu6050_model()
% MPU6050 sensor karakteristikleri + STM32F411CEU6 (I2C) ile gercekci
% olarak elde edilebilecek degerler. Gercekci test hatti (run_quad_pid_test_real.m)
% bu degerleri kullanarak sensor gurultusu/gecikmesini simule eder.
s.gyroNoiseStd  = deg2rad(0.06);   % rad/s, RMS jiroskop gurultusu (DLPF sonrasi)
s.accelNoiseStd = 0.03;            % m/s^2, RMS ivme gurultusu (titresimli govdede)
s.gyroBiasDrift = deg2rad(0.02);   % rad/s, yavas jiroskop bias kaymasi (random walk)
s.cfAlpha       = 0.98;            % tamamlayici filtre (complementary filter) katsayisi
s.hasBaro       = false;           % MPU6050'de barometre YOK -> irtifa PID gercekte calismaz
s.hasMag        = false;           % MPU6050'de manyetometre YOK -> yaw zamanla surukler
s.i2cRate       = 200;             % Hz, STM32F411 + MPU6050 (I2C) icin gercekci dongu hizi
s.dFilterHz     = 25;              % Hz, PID turev teriminin alcak gecis filtre kesim frekansi
end
