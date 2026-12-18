# Firmware PID ayarı — `dron` projesi ↔ MATLAB

Masaüstündeki `dron_flight_controllerr.zip` açıldı →
`C:\Users\ertug\OneDrive\Desktop\dron_flight_controllerr\dron` ve CubeIDE
workspace'ine (`workspace_1.19.0`) import edildi.

## 1. Firmware'deki PID mimarisi (çıkarıldı)

| Özellik | Değer | Kaynak |
|---|---|---|
| Kontrol döngüsü | **100 Hz** (`CONTROL_LOOP_PERIOD_MS = 10`) | `main.c` |
| Yapı | **Tek döngü "level mode"**: açı hatası → P, filtreli gyro → D. Cascade YOK | `main.c` 778-799 |
| D terimi | `-kd * gyro_dps` (ölçümden — setpoint sıçramasında kick yok) | `pid_controller.c` |
| Anti-windup | clamping (doyumda ve hata aynı yönde ise integrali dondur) | `pid_controller.c` |
| `ki == 0` | integral tamamen sıfırlanır | `pid_controller.c` |
| IMU filtresi | complementary: accel LPF 20 Hz, **gyro LPF 30 Hz**, τ = 0.5 s | `IMU_Filter_Init` |
| Mikser (µs) | M1=b+r+p−y, M2=b−r+p+y, M3=b+r−p+y, M4=b−r−p−y | `motor_control.c` |
| Düzeltme sınırı | **±150 µs** (roll/pitch), yaw ±25 µs | `motor_control.h` |
| ESC bandı | idle 1175 µs, max 2000 µs | `motor_control.h` |
| Setpoint | roll/pitch ±10°, yaw hız ±30°/s | `rc_input.h` |
| Donanım | 4× A2212 1000KV, 1045/1047, 3S 2200 mAh, 30A ESC | `AGENTS.md` |

### MEVCUT kazançlar (`main.c` satır 656-661) — **ayarlanmamış**
| Eksen | Kp | Ki | Kd | integral_limit | output_limit |
|---|---|---|---|---|---|
| roll  | **2.8** | 0 | **0** | 50 | 150 |
| pitch | **2.8** | 0 | **0** | 50 | 150 |
| yaw   | **1.0** | 0 | 0 | 20 | 25 |

Sadece P var, **sönümleme (D) yok** → analiz: kapalı-çevrim ωₙ ≈ 8.6 rad/s
(~1.4 Hz), ζ ≈ 0 → adım sonrası **kalıcı ~1.4 Hz salınım** beklenir.

## 2. MATLAB tarafı (firmware'in birebir kopyası)

| Dosya | İş |
|---|---|
| `fw_model_params.m` | Firmware sabitleri + **µs→itki haritası** (kaba; statik itki testiyle güncelle) |
| `fw_pid_new.m` / `fw_pid_update.m` | `PID_Controller_Update`'in birebir MATLAB kopyası |
| `fw_imu_filter.m` | `IMU_Filter_Update` dinamiğinin (gecikme+gürültü) kopyası |
| `fw_gains_current.m` | Yukarıdaki mevcut kazançlar |
| `fw_gains_tuned.m` | **Öneri** kazançlar (aşağıda) — sim ile doğrula |
| `run_fw_sim.m` | Kapalı-çevrim sim: `quad_deriv` plant + firmware PID/mixer, 100 Hz, adım testleri + metrikler |

```matlab
% mevcut hali (salınımı gör):
run_fw_sim
% öneri kazançlar:
GAINS = fw_gains_tuned;  run_fw_sim
```

## 3. Doğrulanmış kazançlar (`fw_gains_tuned.m` — `fw_sim` ile koşuldu)

Model: AUW 982 g, kol 220 mm, Ixx ≈ 0.018, motor ~800 gf (A2212 1000KV + 10×4.7, 3S).

| Eksen | Kp | Ki | Kd | integral_limit | output_limit |
|---|---|---|---|---|---|
| roll / pitch | **3.0** | **0** | **0.75** | 10 | 150 |
| yaw | **3.0** | 0 | 0 | 20 | 40 |

`fw_sim` 8° roll adımı: **rise 0.38 s, overshoot ~%1, settle 0.69 s**, mikser tepe 25 µs
(±150 bütçenin %17'si). Ixx ×0.7–×2.0, itki 6.5–9.5 N, gürültü ×2 → hepsinde stabil,
en kötü overshoot %7 (Ixx tahmininin 2 katı çıkarsa). Ki=0: level mode'da küçük Ki
bile adım cevabına yavaş kuyruk + overshoot ekliyor (sim gösterdi).

**Kalıcı açı ofseti (drift) görürsen** havada: `Ki = 0.3`, `integral_limit = 8`.
Daha keskin isteğe: `Kp 3.2 / Kd 0.75`. Ayar sırası:
1. **Kd**: adım sonrası salınım/çınlama bitene kadar artır (0.3 → 0.7). Motor µs grafiği titremeye başlarsa fazla.
2. **Kp**: cevap yeterince hızlı değilse artır (yükselme süresi ~0.15–0.25 s hedef). Overshoot > %15 olursa geri al veya Kd ekle.
3. **Ki**: havada sabit açı ofseti (drift) kalıyorsa 1 → 4 arası. `integral_limit`'i `Ki·limit ≤ ~40 µs` olacak şekilde tut.
4. **yaw Kp**: burun tutuşu gevşekse 2 → 3.5.

## 4. Firmware'e yazma

`main.c` satır 656-661 zaten öneri değerlerle güncellendi (eski satırlar hemen
üstünde yorum olarak duruyor → tek satır geri alma). Değişen tek şey bu 3 çağrı.

Derleme (CubeIDE GUI: Project ▸ Build Project) veya headless:
```powershell
& "C:\ST\STM32CubeIDE_1.19.0\STM32CubeIDE\stm32cubeidec.exe" `
  --launcher.suppressErrors -nosplash `
  -application org.eclipse.cdt.managedbuilder.core.headlessbuild `
  -data "C:\Users\ertug\STM32CubeIDE\workspace_1.19.0" -build dron/Debug
```
(AGENTS.md'deki komuttaki `C:\Users\Mehmet\...` yanlış — bu makinede `ertug`.)

Flash: CubeIDE ▸ Run (ST-LINK) veya STM32CubeProgrammer ile `dron/Debug/dron.elf`.

## 5. Test sırası (güvenlik — AGENTS.md önceliği #1)

1. **Pervanesiz bench**: arm et, stick ver → motor µs'leri doğru yönde mi tepki veriyor (Live Expressions: `roll_pid_output`, `motor_*_mix_us`). Salınım işareti var mı.
2. **Bağlı / elde sıkı tut**: düşük gaz, küçük açı bozdur → geri toparlıyor mu, çınlıyor mu.
3. **Açık alanda hover**: kısa sıçramalar. Salınım → Kd az / Kp çok. Uyuşuk → Kp az.
4. Sorun varsa yorumdaki eski satırlara dön, tekrar derle.

## 6. Sim'i gerçeğe yaklaştırmak (opsiyonel, en iyisi)

`fw_model_params.m`'deki `F_motor_max / us_thrust0` ve `quad_params.m`'deki `Ixx`
şu an tahmin. Doğrusu:
- **Statik itki testi**: bir motoru tartıya bağlı tut, `motor_throttle_us`'i 1175→1850
  süpür, gram-us tablosu çıkar → `usToF` eğrisini oturt.
- **ESP32/SD uçuş logu** (bkz. `README_sysid_pipeline.md`): `import_flight_log` +
  `identify_rate_plant` gerçek `Ixx`, `tau_motor`, gecikmeyi verir. Bunları
  `quad_params.m` / `fw_model_params.m`'e yaz, `run_fw_sim`'i tekrar koştur, kazançları rötuşla.
