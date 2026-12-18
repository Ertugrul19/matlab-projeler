function configure_drone()
% Bu programi calistirdiginizda size dronunuzla ilgili birkac soru sorar
% ve quad_params.m dosyasini bu bilgilere gore otomatik gunceller.
% NOT: Simulasyon 4 motorlu X konfigurasyonu (klasik quadcopter) icin
% tasarlanmistir.
clc;
fprintf('=== Drone Parametrelerini Gir ===\n');
fprintf('(Bu program quad_params.m dosyasini dronunuza gore gunceller)\n\n');

% Ilk calistirmada orijinal (varsayilan) dosyayi yedekle
if ~isfile('quad_params_default_backup.m')
    copyfile('quad_params.m','quad_params_default_backup.m');
    fprintf('(Orijinal quad_params.m, quad_params_default_backup.m olarak yedeklendi)\n\n');
end

m_g = input('1) Dronun toplam agirligi - PIL DAHIL (gram): ');
while isempty(m_g) || m_g <= 0 || m_g > 20000
    m_g = input('   Gecersiz deger. Tekrar gir (gram, orn 984): ');
end

fprintf('\n2) Merkezden motora kol uzunlugu (mm)\n');
fprintf('   NOT: "frame boyutu" (orn 250 class) DEGIL, motorun TAM ORTASINA olan mesafe.\n');
fprintf('   Tipik degerler: 5 inch racing drone icin ~100-130mm, daha buyuk cinelifter icin ~200-300mm.\n');
L_mm = input('   Kol uzunlugu (mm): ');
while isempty(L_mm) || L_mm < 40 || L_mm > 800
    fprintf('   UYARI: %g mm gercekci degil (gecerli aralik: 40-800mm). Cok kucuk/buyuk bir sayi girdiysen tekrar dene.\n', L_mm);
    L_mm = input('   Kol uzunlugu (mm): ');
end

S     = input('3) Pil hucre sayisi (S)  [orn 4S LiPo icin 4]: ');
cap_mAh = input('4) Pil kapasitesi (mAh): ');

fprintf('\n5) Motor basina MAKSIMUM ITKIYI biliyor musunuz?\n');
fprintf('   (Motor/pervane satici sayfasinda genelde "Max Thrust: XXXXg" yazar)\n');
thrust_g = input('   Biliyorsaniz gram olarak girin, bilmiyorsaniz 0 yazin: ');

if thrust_g > 0
    Fmax_g = thrust_g;
else
    fprintf('\n   Tahmini hesap icin birkac bilgi daha lazim:\n');
    KV     = input('   Motor KV degeri (orn 2400): ');
    propIn = input('   Pervane capi (inch) (orn 5): ');

    V  = S*3.7;             % nominal LiPo hucre voltaji
    Dm = propIn*0.0254;     % inch -> metre
    rpm = KV*V*0.65;        % YUK ALTINDA ~%65 (bos KV*V degil) - eski surumde bu carpan yoktu
    n   = rpm/60;           % dev/sn
    rho = 1.225;            % hava yogunlugu kg/m^3
    Ct  = 0.10;             % statik itki katsayisi (kaba)

    Fmax_N = Ct*rho*n^2*Dm^4;
    Fmax_g = Fmax_N/9.81*1000;
    Fmax_g = min(max(Fmax_g, 0.3*m_g), 3.0*m_g);   % supheli tahmini makul araliga sinirla
    fprintf('   -> Tahmini motor basina maksimum itki: %.0f g  (KABA TAHMIN; STATIK ITKI TESTI onerilir)\n', Fmax_g);
end

m    = m_g/1000;
L    = L_mm/1000;
Fmax = Fmax_g/1000*9.81;   % Newton

% Atalet momenti kaba tahmini: kutlenin bir kismi kollarda/motorlarda,
% geri kalani (pil, govde) merkeze yakin kabul edilir.
motorMassFrac = 0.5;
m_arm = motorMassFrac*m;
Ixx = m_arm*L^2/2;
Iyy = Ixx;
Izz = m_arm*L^2;

% quad_params.m dosyasini yeniden yaz
fid = fopen('quad_params.m','w');
fprintf(fid, 'function p = quad_params()\n');
fprintf(fid, '%% Bu dosya configure_drone.m ile OTOMATIK olusturuldu.\n');
fprintf(fid, '%% Toplam agirlik: %.0f g, Kol: %.0f mm, Pil: %dS %dmAh\n', m_g, L_mm, S, cap_mAh);
fprintf(fid, 'p.m   = %.4f;   %% kg\n', m);
fprintf(fid, 'p.g   = 9.81;\n');
fprintf(fid, 'p.L   = %.4f;   %% m\n', L);
fprintf(fid, 'p.Ixx = %.6f;\n', Ixx);
fprintf(fid, 'p.Iyy = %.6f;\n', Iyy);
fprintf(fid, 'p.Izz = %.6f;\n', Izz);
fprintf(fid, 'p.kyaw      = 0.02;\n');
fprintf(fid, 'p.Fmax      = %.4f;  %% N (motor basina)\n', Fmax);
fprintf(fid, 'p.tau_motor = 0.02;\n');
fprintf(fid, 'p.kd_trans  = 0.15;\n');
fprintf(fid, 'p.ctrl_delay_s = 0.006;  %% s, sensor+hesap+ESC saf gecikme\n');
fprintf(fid, 'end\n');
fclose(fid);

totalMaxThrust_g = Fmax_g*4;
twr = totalMaxThrust_g/m_g;

fprintf('\n--- OZET ---\n');
fprintf('Toplam agirlik        : %.0f g\n', m_g);
fprintf('Kol uzunlugu           : %.0f mm\n', L_mm);
fprintf('Motor basina max itki  : %.0f g  (%.2f N)\n', Fmax_g, Fmax);
fprintf('Toplam max itki        : %.0f g\n', totalMaxThrust_g);
fprintf('Itki / Agirlik orani   : %.2f\n', twr);

if twr < 1.5
    fprintf('\nUYARI: Itki/Agirlik orani dusuk (<1.5). Drone zor havalanir, PID icin manevra payi az olabilir.\n');
elseif twr > 4
    fprintf('\nNOT: Itki/Agirlik orani cok yuksek (>4). Kontrol hassas olabilir, kucuk PID hatalarinda bile sert tepki gorebilirsin.\n');
end

fprintf('\nquad_params.m guncellendi. Simdi "run_quad_pid_test" yazip calistirabilirsin.\n');
fprintf('(Eski/varsayilan degerlere donmek istersen: quad_params_default_backup.m -> quad_params.m olarak kopyala)\n');
end
