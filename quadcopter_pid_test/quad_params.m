function p = quad_params()
% Bu dosya configure_drone.m ile OTOMATIK olusturuldu (elle de duzenlenebilir).
% Toplam agirlik: 982 g, Kol: 220 mm, Pil: 3S 2500mAh
p.m   = 0.9820;   % kg
p.g   = 9.81;
p.L   = 0.2200;   % m (merkez -> motor)
% Ixx/Iyy ~ (4 motor+ESC ~0.33 kg @ 0.22 m rim) + arms + merkezdeki pil/FC.
% 10" pervaneli 982 g / 220 mm sinif icin ~0.018 kg*m^2. STATIK/ID testiyle guncelle.
p.Ixx = 0.018;    % kg*m^2  (tahmin - identify_rate_plant ile guncelle)
p.Iyy = 0.018;
p.Izz = 0.032;    % yaw ekseni (~2*Ixx)
p.kyaw      = 0.02;     % yaw tork/itki orani
p.Fmax      = 11.8;     % N (motor basina) -- TWR ~4.9.
                        % ESKI DEGER 92.9 N GERCEKCI DEGILDI (TWR ~38). Statik
                        % itki testi veya hover gazindan geri-hesap ile guncelleyin.
p.tau_motor = 0.02;     % s, motor+ESC 1. derece gecikme (identify_rate_plant ile guncelle)
p.kd_trans  = 0.15;     % N*s/m, dogrusal hava surtunmesi
p.ctrl_delay_s = 0.006; % s, sensor okuma + hesap + ESC guncelleme toplam SAF gecikme.
                        % run_quad_pid_test*.m bunu Fcmd'ye FIFO ile uygular.
end
