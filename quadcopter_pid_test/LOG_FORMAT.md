# Uçuş logu formatı (STM32 → ESP32 → SD → MATLAB)

Bu şema üç yerde **aynı** olmalı: STM32 telemetri paketi, ESP32 CSV yazıcı,
MATLAB `import_flight_log.m`.

## Kayıt hızı
- Hedef **1000 Hz**, en az 500 Hz. (Motor/rate dinamiği ~50–100 Hz; Nyquist.)
- Her satır bir kontrol döngüsü.

## Sütunlar (CSV başlığı birebir bu isimler)

| Sütun | Birim | Zorunlu | Açıklama |
|---|---|---|---|
| `t_us` | µs | ✔ | STM32 `micros()` — **tek saat**, senkron buradan gelir |
| `dt_us` | µs | – | döngü periyodu (yoksa `t_us` farkından türetilir) |
| `gyro_x/y/z` | rad/s | ✔ | jiroskop, **kontrolcünün gördüğü (filtreli)** |
| `gyroraw_x/y/z` | rad/s | – | filtre öncesi ham jiroskop (filtre gecikmesi analizi) |
| `acc_x/y/z` | m/s² | – | ivmeölçer özgül kuvvet (itki haritası fit + doğrulama). `acc_z` yukarı + |
| `att_phi/theta/psi` | rad | – | STM32'nin kendi açı tahmini (complementary/Mahony) |
| `sp_phi/theta/psi` | rad | – | açı setpoint'leri |
| `sp_p/q/r` | rad/s | – | rate setpoint'leri = açı döngüsü çıkışı |
| `tau_x/y/z` | N·m | – | tork komutları = rate döngüsü çıkışı (varsa en temiz ID) |
| `m1..m4` | 0..1 | ✔* | normalize motor komutu (veya µs; `import` kare alır) |
| `erpm1..4` | eRPM | – | bidirectional DShot telemetri. Varsa motor gecikmesi ayrıştırılır |
| `vbat` | V | ✔* | batarya voltajı (itki ∝ V; sag normalizasyonu) |
| `sysid` | 0/1 | – | 1 = chirp/uyarım aktif. `import` sadece bu pencereyi kullanır |

\* `m1..m4` **veya** `erpm1..4`'ten en az biri; `vbat` yoksa `import` 1.0 varsayar (V normalizasyonu kapanır).

## Örnek satır
```
t_us,dt_us,gyro_x,gyro_y,gyro_z,gyroraw_x,gyroraw_y,gyroraw_z,acc_x,acc_y,acc_z,att_phi,att_theta,att_psi,sp_phi,sp_theta,sp_psi,sp_p,sp_q,sp_r,m1,m2,m3,m4,erpm1,erpm2,erpm3,erpm4,vbat,sysid
1250000,1000,0.012,-0.004,0.001,0.031,-0.018,0.006,0.05,-0.02,9.83,0.021,-0.010,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.503,0.498,0.499,0.504,0,0,0,0,11.03,1
```

## Binary paket (yüksek hızda önerilir; PC'de CSV'ye çevrilir)

```c
struct __attribute__((packed)) LogFrame {   // ~48 byte -> 1 kHz'de ~48 KB/s
    uint16_t sync;          // 0xA55A
    uint32_t t_us;
    int16_t  gyro_f[3];     // rad/s * 1000
    int16_t  gyro_raw[3];   // rad/s * 1000
    int16_t  acc[3];        // m/s^2 * 1000
    int16_t  att[3];        // rad   * 10000
    int16_t  sp_ang[3];     // rad   * 10000
    int16_t  sp_rate[3];    // rad/s * 1000
    int16_t  tau[3];        // N*m   * 1000   (opsiyonel; yoksa 0)
    uint16_t m[4];          // 0..2000
    uint16_t erpm[4];       // 0 = yok
    uint16_t vbat_mv;
    uint8_t  sysid;         // 0/1
    uint8_t  crc8;          // sync haric tum byte'lar uzerinde
};
```

## Kurallar
- **Zaman:** her frame `t_us` = STM32 saati. ESP32 varış zamanına asla güvenme.
- **Sıra:** `m1..m4` motor indeksleri `quad_mixer.m` / `quad_deriv.m` ile aynı
  (M1 ön-sağ, M2 arka-sağ, M3 arka-sol, M4 ön-sol — X konfig, kendi kartına göre doğrula).
- **CRC + sync:** bozuk byte sonrası tekrar hizalanabilmek için şart.
- `sysid=1` penceresinde setpoint'e/mixer'a chirp bindirilir (`make_sysid_chirp.m` ile aynı matematik).
