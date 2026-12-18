function g = init_gains_real()
% GERCEKCI (STM32F411 + MPU6050) kazanc seti. init_gains.m'deki "ideal"
% (mukemmel state feedback) kazanclara gore, sensor gurultusu + tamamlayici
% filtre gecikmesi + I2C dongu hizi hesaba katilarak biraz DAHA TEDBIRLI
% baslangic degerleri kullanilir.
%
% GUVENLIK: Bu degerleri karta yukledikten sonra ONCE pervaneSIZ (propless)
% bench testi yapin, sonra pervaneyle elle sikica tutarak/bagli halde kucuk
% adimlarla P/D kazanclarini arttirarak ayarlayin.
mkpid = @(Kp,Ki,Kd) struct('Kp',Kp,'Ki',Ki,'Kd',Kd,'integ',0,'prevErr',0,'dFilt',0);

% --- Irtifa: MPU6050'de irtifa sensoru YOK. Bu dongu yalnizca simulasyonun
%     havada sabit kalmasi icin var; kartinizda gaz elle verilir. ---
g.z     = mkpid(8.0, 2.0, 6.0);

% --- Tutum (attitude) aci donguleri: MPU6050 tahminine (att.phi/theta/psi)
%     dayandigi icin ideal surumden daha dusuk P ile baslaniyor. ---
g.phi   = mkpid(4.0, 0.0, 0.0);
g.theta = mkpid(4.0, 0.0, 0.0);
g.psi   = mkpid(2.5, 0.0, 0.0);

% --- Ic hiz (rate) donguleri: gurultulu jiroskop olcumu + filtreli D terimi
%     kullanilir (pid_update_filtered, kesim frekansi mpu6050_model().dFilterHz). ---
g.p     = mkpid(0.07, 0.0, 0.0018);
g.q     = mkpid(0.07, 0.0, 0.0018);
g.r     = mkpid(0.12, 0.0, 0.0040);
end
