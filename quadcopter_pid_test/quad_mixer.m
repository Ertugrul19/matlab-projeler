function F = quad_mixer(T, taux, tauy, tauz, p)
% Istenen toplam itki (T) ve torklardan (taux,tauy,tauz) X konfigurasyonu
% icin 4 motor kuvvetini hesaplar (mixing matrisinin tersini alarak).
La = p.L/sqrt(2);
A = [ 1,    1,    1,    1;
      La,  -La,  -La,   La;
     -La,  -La,   La,   La;
     -p.kyaw, p.kyaw, -p.kyaw, p.kyaw];

u = [T; taux; tauy; tauz];
F = A\u;
F = min(max(F, 0), p.Fmax);  % motor kuvveti negatif olamaz, Fmax ile sinirli
end
