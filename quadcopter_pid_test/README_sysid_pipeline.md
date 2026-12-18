# ESP32/SD uçuş logu → daha iyi PID (sistem kimliklendirme hattı)

## Fikir
MATLAB simülasyonundaki plant parametreleri (`quad_params.m`: `Ixx`, `tau_motor`,
`Fmax`, `kyaw`, gecikme) tahmin. Gerçek uçuştan **giriş (tork komutu) + çıkış
(jiroskop)** senkron kaydedip sistem kimliklendirme ile veri-tabanlı model
çıkarıyoruz; PID'i o modele göre ayarlıyoruz. Simülasyon = gerçek olunca kazançlar
ilk uçuşta oturur.

## Dosyalar

| Dosya | İş |
|---|---|
| `LOG_FORMAT.md` | STM32 ↔ ESP32 ↔ MATLAB ortak log şeması |
| `make_sysid_chirp.m` | Chirp uyarım sinyali (STM32 firmware'i de aynısını üretir) |
| `run_sysid_sim.m` | **Sentetik** uçuş logu üretir (`synthetic_flight_log.csv`) — donanımsız test |
| `import_flight_log.m` | CSV → MATLAB; itki haritası (`kf`) fit; `u_roll/u_pitch/u_yaw` kurar |
| `identify_rate_plant.m` | Bir eksen için `Ixx`, `tau`, `delay`, transfer fonksiyonu `G` |
| `quad_deriv_grey.m` | Parametreli plant (opsiyonel tam nonlineer grey-box fit için) |
| `retune_from_id.m` | `G`'den rate + açı PID → `init_gains_identified.m` yazar |

Düzeltilen mevcut dosyalar: `pid_update.m`, `pid_update_filtered.m` (ilk-adım türev
sıçraması + anti-windup), `quad_params.m` (`Fmax` 92.9→11.8 N, `ctrl_delay_s` eklendi),
`configure_drone.m` (itki tahmini + gecikme alanı), `run_quad_pid_test*.m` (saf gecikme FIFO).

## Şimdi çalıştır (donanım yok — zinciri doğrula)

```matlab
run_sysid_sim                         % synthetic_flight_log.csv üretir
L  = import_flight_log('synthetic_flight_log.csv');
Rr = identify_rate_plant(L, 'roll',  true);
Rp = identify_rate_plant(L, 'pitch', true);
Ry = identify_rate_plant(L, 'yaw');
g  = retune_from_id(Rr, Rp, Ry);      % init_gains_identified.m yazar
```
`Rr.Ixx` ≈ `quad_params().Ixx` ve `Rr.tau` ≈ `tau_motor` çıkıyorsa hat sağlam.
(System Identification Toolbox yoksa `identify_rate_plant` en-küçük-kareler moduna
düşer, daha kaba ama çalışır.)

## Gerçek donanımla döngü

1. **STM32 firmware:** `LOG_FORMAT.md` paketini UART'tan 1 kHz bas. `make_sysid_chirp.m`
   ile birebir aynı chirp'i bir "sysID modu"nda `sp_phi`'ye (sonra `theta`, `psi`)
   veya doğrudan mixer çıkışına bindir; `sysid` bitini set et.
2. **ESP32:** UART RX (DMA + ring buffer) → çift buffer → SD'ye blok yaz. (Bağlantı: aşağıda.)
3. **Uçuş:** güvenli alanda, yükseklikte, küçük genlikli. Baseline kazançlar + 3×~20 s chirp.
4. **MATLAB:** SD'den kartı al → (binary ise) CSV'ye çevir → yukarıdaki 5 satırı çalıştır.
5. **Doğrula:** `run_quad_pid_test_real.m` içinde `init_gains_real` yerine
   `init_gains_identified` çağır; identifikasyondan çıkan `Ixx/tau/delay`'i
   `quad_params.m`'e yaz. Simülasyon adım cevabı ile gerçek uçuş adım cevabını üst üste koy.
6. Sapma varsa modeli düzelt, 3'e dön. Genelde 2–3 turda oturur.

## Notlar / tuzaklar
- **eRPM logla** (bidirectional DShot) → motor gecikmesi itki haritasından ayrışır, `tau` daha temiz.
- Batarya sag: `import_flight_log` `vbat` ile normalize eder; `vbat` yoksa bu kapanır.
- FC iç jiroskop filtresi faz gecikmesi ekler → hem `gyro` hem `gyroraw` logla.
- `configure_drone.m` çalıştırırsan `quad_params.m` yeniden yazılır; identifikasyondan
  çıkan değerleri sonra tekrar elle gir.
- `Fmax` hâlâ tahmin: statik itki testi yap ya da hover'da `sum(F)=m·g`'den geri hesapla.
