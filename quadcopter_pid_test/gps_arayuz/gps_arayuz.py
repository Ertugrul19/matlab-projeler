"""
gps_arayuz.py - GPS yer istasyonu arayuzu (donanim olmadan calisir)

Calistirma:
    python gps_arayuz.py

Donanim yokken SimuleGPS sahte veri uretir.
Gercek GPS gelince main() icinde SeriNmeaGPS'e gec.

Opsiyonel:
    pip install tkintermapview      # gercek harita
    pip install pyserial pynmea2    # gercek GPS (seri/NMEA)
"""

import math
import random
import tkinter as tk
from tkinter import ttk
from dataclasses import dataclass
from datetime import datetime, timezone

try:
    import tkintermapview
    HARITA_VAR = True
except ImportError:
    HARITA_VAR = False


# ---------------------------------------------------------------- veri modeli
@dataclass
class GpsVeri:
    zaman: datetime
    enlem: float
    boylam: float
    yukseklik_m: float
    hiz_kmh: float
    yon_derece: float
    uydu_sayisi: int
    fix_kalitesi: int          # 0=yok, 1=GPS, 2=DGPS
    hdop: float

    @property
    def fix_var(self) -> bool:
        return self.fix_kalitesi > 0


# ---------------------------------------------------------------- kaynaklar
class GpsKaynak:
    def baglan(self): ...
    def oku(self): ...          # GpsVeri | None dondurur
    def kapat(self): ...


class SimuleGPS(GpsKaynak):
    """Donanim yokken rastgele yuruyusle sahte telemetri uretir."""

    def __init__(self, enlem=39.925018, boylam=32.837121):
        self.enlem, self.boylam = enlem, boylam
        self.yukseklik = 850.0
        self.hiz = 0.0
        self.yon = random.uniform(0, 360)

    def baglan(self):
        pass

    def oku(self) -> GpsVeri:
        self.yon = (self.yon + random.uniform(-15, 15)) % 360
        self.hiz = max(0.0, min(60.0, self.hiz + random.uniform(-3, 3)))
        mesafe_m = self.hiz * (1000 / 3600)                     # ~1 sn'lik adim
        self.enlem += (mesafe_m * math.cos(math.radians(self.yon))) / 111_320
        self.boylam += (mesafe_m * math.sin(math.radians(self.yon))) / (
            111_320 * math.cos(math.radians(self.enlem))
        )
        self.yukseklik += random.uniform(-1.5, 1.5)
        return GpsVeri(
            zaman=datetime.now(timezone.utc),
            enlem=self.enlem,
            boylam=self.boylam,
            yukseklik_m=round(self.yukseklik, 1),
            hiz_kmh=round(self.hiz, 1),
            yon_derece=round(self.yon, 1),
            uydu_sayisi=random.randint(7, 12),
            fix_kalitesi=1,
            hdop=round(random.uniform(0.8, 1.8), 2),
        )

    def kapat(self):
        pass


class SeriNmeaGPS(GpsKaynak):
    """Gercek GPS. Gerekli: pip install pyserial pynmea2"""

    def __init__(self, port="COM5", baud=9600):
        self.port, self.baud = port, baud
        self._ser = None
        self._son = None

    def baglan(self):
        import serial
        self._ser = serial.Serial(self.port, self.baud, timeout=1)

    def oku(self):
        import pynmea2
        if self._ser is None:
            return None
        try:
            satir = self._ser.readline().decode("ascii", "replace").strip()
        except Exception:
            return self._son
        if not satir.startswith("$"):
            return self._son
        try:
            msg = pynmea2.parse(satir)
        except pynmea2.ParseError:
            return self._son

        tip = satir[3:6]
        if tip == "GGA" and msg.gps_qual is not None:
            self._son = GpsVeri(
                zaman=datetime.now(timezone.utc),
                enlem=msg.latitude,
                boylam=msg.longitude,
                yukseklik_m=float(msg.altitude or 0.0),
                hiz_kmh=self._son.hiz_kmh if self._son else 0.0,
                yon_derece=self._son.yon_derece if self._son else 0.0,
                uydu_sayisi=int(msg.num_sats or 0),
                fix_kalitesi=int(msg.gps_qual or 0),
                hdop=float(msg.horizontal_dil or 0.0),
            )
        elif tip == "RMC" and self._son:
            if msg.spd_over_grnd is not None:
                self._son.hiz_kmh = round(float(msg.spd_over_grnd) * 1.852, 1)
            if msg.true_course is not None:
                self._son.yon_derece = float(msg.true_course)
        return self._son

    def kapat(self):
        if self._ser:
            self._ser.close()


# ---------------------------------------------------------------- arayuz
class GpsArayuz(tk.Tk):
    GUNCELLEME_MS = 500

    def __init__(self, kaynak: GpsKaynak):
        super().__init__()
        self.kaynak = kaynak
        self.iz = []
        self.harita_marker = None
        self._yol = None

        self.title("GPS Yer Istasyonu")
        self.geometry("900x560")
        self.minsize(700, 460)

        self._arayuzu_kur()
        self.kaynak.baglan()
        self.after(self.GUNCELLEME_MS, self._dongu)

    def _arayuzu_kur(self):
        ana = ttk.Frame(self, padding=10)
        ana.pack(fill="both", expand=True)
        ana.columnconfigure(1, weight=1)
        ana.rowconfigure(0, weight=1)

        sol = ttk.LabelFrame(ana, text="Telemetri", padding=10)
        sol.grid(row=0, column=0, sticky="ns", padx=(0, 10))

        self.degerler = {}
        alanlar = [
            ("durum", "Durum"), ("enlem", "Enlem"), ("boylam", "Boylam"),
            ("yukseklik", "Yukseklik"), ("hiz", "Hiz"), ("yon", "Yon"),
            ("uydu", "Uydu"), ("hdop", "HDOP"), ("zaman", "UTC Zaman"),
        ]
        for i, (anahtar, etiket) in enumerate(alanlar):
            ttk.Label(sol, text=etiket + ":").grid(row=i, column=0, sticky="w", pady=3)
            lbl = ttk.Label(sol, text="-", font=("Consolas", 11, "bold"))
            lbl.grid(row=i, column=1, sticky="e", padx=(12, 0), pady=3)
            self.degerler[anahtar] = lbl

        if HARITA_VAR:
            self.harita = tkintermapview.TkinterMapView(ana, corner_radius=0)
            self.harita.grid(row=0, column=1, sticky="nsew")
            self.harita.set_zoom(16)
        else:
            self.tuval = tk.Canvas(ana, bg="#0b1622", highlightthickness=0)
            self.tuval.grid(row=0, column=1, sticky="nsew")
            ttk.Label(ana, text="(Harita icin: pip install tkintermapview)",
                      foreground="gray").grid(row=1, column=1, sticky="w", pady=(4, 0))

    def _dongu(self):
        veri = self.kaynak.oku()
        if veri is not None:
            self._guncelle(veri)
        self.after(self.GUNCELLEME_MS, self._dongu)

    def _guncelle(self, v: GpsVeri):
        d = self.degerler
        if v.fix_var:
            d["durum"].config(text=f"FIX ({v.fix_kalitesi})", foreground="green")
        else:
            d["durum"].config(text="FIX YOK", foreground="red")
        d["enlem"].config(text=f"{v.enlem:.6f}")
        d["boylam"].config(text=f"{v.boylam:.6f}")
        d["yukseklik"].config(text=f"{v.yukseklik_m:.1f} m")
        d["hiz"].config(text=f"{v.hiz_kmh:.1f} km/s")
        d["yon"].config(text=f"{v.yon_derece:.0f}")
        d["uydu"].config(text=str(v.uydu_sayisi))
        d["hdop"].config(text=f"{v.hdop:.2f}")
        d["zaman"].config(text=v.zaman.strftime("%H:%M:%S"))

        if not v.fix_var:
            return
        self.iz.append((v.enlem, v.boylam))
        self.iz = self.iz[-500:]

        if HARITA_VAR:
            self.harita.set_position(v.enlem, v.boylam)
            if self.harita_marker is None:
                self.harita_marker = self.harita.set_marker(v.enlem, v.boylam, text="Arac")
            else:
                self.harita_marker.set_position(v.enlem, v.boylam)
            if len(self.iz) > 1:
                if self._yol is not None:
                    self._yol.delete()
                self._yol = self.harita.set_path(self.iz)
        else:
            self._iz_ciz()

    def _iz_ciz(self):
        c = self.tuval
        c.delete("all")
        if len(self.iz) < 2:
            return
        es = [p[0] for p in self.iz]
        bs = [p[1] for p in self.iz]
        min_e, max_e, min_b, max_b = min(es), max(es), min(bs), max(bs)
        g = c.winfo_width() or 500
        y = c.winfo_height() or 400
        k = 30

        def esle(e, b):
            x = g / 2 if max_b - min_b < 1e-9 else k + (b - min_b) / (max_b - min_b) * (g - 2 * k)
            py = y / 2 if max_e - min_e < 1e-9 else y - k - (e - min_e) / (max_e - min_e) * (y - 2 * k)
            return x, py

        noktalar = [esle(e, b) for e, b in self.iz]
        c.create_line(noktalar, fill="#39c", width=2, smooth=True)
        sx, sy = noktalar[-1]
        c.create_oval(sx - 5, sy - 5, sx + 5, sy + 5, fill="#f43", outline="")
        c.create_text(60, 15, fill="gray", text="Iz (yerel olcek)", anchor="w")


# ---------------------------------------------------------------- giris
def main():
    kaynak = SimuleGPS()                      # donanim yokken
    # kaynak = SeriNmeaGPS("COM5", 9600)      # gercek GPS baglaninca

    uygulama = GpsArayuz(kaynak)
    uygulama.mainloop()
    kaynak.kapat()


if __name__ == "__main__":
    main()
