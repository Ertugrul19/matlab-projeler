function test_joystick()
% Kumandanin hangi ekseninin hangi kumada (throttle/roll/pitch/yaw) karsilik
% geldigini bulmak icin. Calistir, sonra sirayla her cubugu/svicci hareket
% ettir, hangi sayinin degistigini gozlemle. 20 saniye sonra otomatik durur.
j = vrjoystick(1);
c = caps(j);
fprintf('Kumanda bulundu: %d eksen, %d buton, %d POV\n', c.Axes, c.Buttons, c.POVs);
fprintf('Her cubugu/svicci teker teker hareket ettir, hangi eksen/buton degisiyor izle.\n');
fprintf('Ctrl+C ile istedigin zaman durdurabilirsin.\n\n');

tStart = tic;
while toc(tStart) < 20
    [ax, btn] = read(j);
    axStr = sprintf('%7.3f', ax);
    btnStr = sprintf('%d', btn);
    fprintf('\rEksenler: [%s]   Butonlar: [%s]   ', axStr, btnStr);
    pause(0.1);
end
fprintf('\n\nBitti. close(j) ile joystick baglantisini serbest birakiyorum.\n');
close(j);
end
