import sys, pandas as pd, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

OUT = sys.argv[1]
DATA = sys.argv[2]
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 8, "axes.spines.top": False,
                     "axes.spines.right": False, "axes.edgecolor": "#999", "axes.labelcolor": "#191919",
                     "xtick.color": "#666", "ytick.color": "#666", "axes.grid": True, "grid.color": "#e6e6e6",
                     "grid.linewidth": 0.6})
BLUE, ORANGE, AQUA, GRAY = "#257de0", "#f47230", "#00b894", "#8a8a8a"
TXT = "#191919"


def box(ax, x, y, w, h, text, fc="#eef4fc", ec=BLUE, fs=7.5, bold=False):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.01,rounding_size=0.015",
                                fc=fc, ec=ec, lw=1))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs, color=TXT,
            fontweight="bold" if bold else "normal", linespacing=1.25)


def arrow(ax, x1, y1, x2, y2, label=None, both=False, lx=0, ly=0.015):
    ax.annotate("", xy=(x2, y2), xytext=(x1, y1),
                arrowprops=dict(arrowstyle="<|-|>" if both else "-|>", color="#555", lw=0.9,
                                shrinkA=0, shrinkB=0, mutation_scale=8))
    if label:
        ax.text((x1 + x2) / 2 + lx, (y1 + y2) / 2 + ly, label, ha="center", va="bottom", fontsize=6.3,
                color="#444")


# ---- Şekil 1: sistem blok diyagramı ----
fig, ax = plt.subplots(figsize=(6.3, 3.0))
ax.set_xlim(-0.02, 1.03); ax.set_ylim(-0.03, 0.95); ax.axis("off")
box(ax, 0.00, 0.70, 0.20, 0.20, "Platform IMU\nMPU6050\n(I2C1, PB6/PB9)")
box(ax, 0.00, 0.40, 0.20, 0.20, "Taban IMU\nMPU6050\n(I2C3, PA8/PC9)")
box(ax, 0.00, 0.08, 0.20, 0.20, "Mavi buton (PA0)\nMod seçimi", fc="#f4f4f4", ec=GRAY)
box(ax, 0.32, 0.22, 0.30, 0.68,
    "STM32F407G-DISC1\n(168 MHz Cortex-M4F)\n\n500 Hz kontrol döngüsü\n• IMU okuma + kalibrasyon\n"
    "• Tamamlayıcı / Madgwick\n• PID (FB) + ileri besleme (FF)\n• Servo PWM (TIM1, 50 Hz)\n"
    "• Sarsıntı üreteci\n• Telemetri 250 Hz (USART2)", fc="#e3effc", bold=False, fs=6.5)
box(ax, 0.74, 0.74, 0.26, 0.16, "Roll servo MG90S (PE9)\nPitch servo MG90S (PE11)", fc="#fdece3", ec=ORANGE)
box(ax, 0.74, 0.50, 0.26, 0.16, "Sarsıntı servosu\nMG996R (PE13)", fc="#fdece3", ec=ORANGE)
box(ax, 0.74, 0.22, 0.26, 0.20, "Raspberry Pi Model B\nYer istasyonu (Python)\nCSV kayıt, otomatik test,\nweb arayüzü :8000",
    fc="#e0f6f0", ec=AQUA, fs=6.8)
box(ax, 0.74, 0.00, 0.26, 0.12, "Dizüstü tarayıcı\n(Ethernet + SSH tüneli)", fc="#f4f4f4", ec=GRAY, fs=6.8)
box(ax, 0.32, 0.00, 0.30, 0.13, "5 V / 5 A adaptör → servolar\nUSB → STM32, ortak GND", fc="#fff6dd", ec="#d28e05", fs=6.8)
arrow(ax, 0.20, 0.80, 0.32, 0.80, "I2C 400 kHz")
arrow(ax, 0.20, 0.50, 0.32, 0.50, "I2C 400 kHz")
arrow(ax, 0.20, 0.18, 0.32, 0.30, "GPIO")
arrow(ax, 0.62, 0.82, 0.74, 0.82, "PWM")
arrow(ax, 0.62, 0.58, 0.74, 0.58, "PWM")
arrow(ax, 0.62, 0.30, 0.74, 0.30, "UART\n230400", both=True, ly=0.01)
arrow(ax, 0.87, 0.22, 0.87, 0.12, None, both=True)
ax.text(0.885, 0.165, "HTTP/SSE", fontsize=6.3, color="#444", va="center")
fig.savefig(f"{OUT}/sekil1_blok.png", dpi=220, bbox_inches="tight"); plt.close(fig)

# ---- Şekil 3: yazılım akışı ----
fig, ax = plt.subplots(figsize=(6.3, 3.1))
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
ax.text(0.22, 0.97, "STM32 (firmware/core + app + board)", ha="center", fontsize=7.5, fontweight="bold")
steps = [("TIM6 kesmesi (2 ms) → döngü başı\nwatchdog 200 ms", 0.86), ("İki IMU oku (I2C1, I2C3)\nhata → kırmızı LED, Park", 0.72),
         ("Kalibrasyon bitti mi?\n(2 s hareketsiz: jiroskop sapması\n+ taban sıfırı)", 0.56),
         ("Filtre: tamamlayıcı ve Madgwick\nbirlikte; seçili olan kontrole", 0.40),
         ("Mod: PARK / FB / FB+FF / KAPALI\nu = PID(e) + FF; e = ref − platform", 0.24),
         ("Servo PWM yaz (1000–2000 µs)\n2 döngüde bir telemetri gönder", 0.08)]
for t, y in steps:
    box(ax, 0.04, y - 0.055, 0.36, 0.11, t, fs=6.6)
for (_, y1), (_, y2) in zip(steps, steps[1:]):
    arrow(ax, 0.22, y1 - 0.055, 0.22, y2 + 0.055)
ax.annotate("", xy=(0.04, 0.86), xytext=(0.04, 0.08), arrowprops=dict(arrowstyle="-|>", color="#555", lw=0.9,
            connectionstyle="arc,angleA=180,angleB=180,armA=12,armB=12,rad=0", mutation_scale=8))
ax.text(0.005, 0.47, "500 Hz", rotation=90, fontsize=6.5, color="#444", va="center")
ax.text(0.51, 0.48, "UART 230400\n0xAA55 | tip | sıra |\nuzunluk | veri | CRC", fontsize=6, color="#444", ha="center", va="center")
ax.text(0.79, 0.97, "Raspberry Pi (groundstation/)", ha="center", fontsize=7.5, fontweight="bold")
ps = [("sources.py: seri port oku\n0xAA55 çerçeve + CRC-16", 0.80), ("station.py: çöz, kayıp say,\nCSV'ye yaz, otomatik test", 0.58),
      ("server.py: HTTP API +\nSSE akışı (canlı grafik)", 0.36), ("static/: tarayıcı arayüzü\nmod/kazanç/τ düğmeleri", 0.14)]
for t, y in ps:
    box(ax, 0.62, y - 0.06, 0.34, 0.12, t, fc="#e0f6f0", ec=AQUA, fs=6.6)
for (_, y1), (_, y2) in zip(ps, ps[1:]):
    arrow(ax, 0.79, y1 - 0.06, 0.79, y2 + 0.06, both=True)
arrow(ax, 0.40, 0.72, 0.62, 0.72, "telemetri 250 Hz")
arrow(ax, 0.62, 0.24, 0.40, 0.24, "komut paketi")
fig.savefig(f"{OUT}/sekil3_yazilim.png", dpi=220, bbox_inches="tight"); plt.close(fig)

# ---- Şekil 4: sonuçlar ----
fig, axs = plt.subplots(1, 3, figsize=(7.0, 2.35), gridspec_kw={"width_ratios": [1.7, 1, 1]})
d = pd.read_csv(f"{DATA}/final_5deg_1Hz_tau30.csv")
t0 = d.time_ms.iloc[0]
ax = axs[0]
ax.plot((d.time_ms - t0) / 1000, d.base_roll - d.base_roll.mean(), color=GRAY, lw=0.8, label="Taban")
seg_col = {"KAPALI": BLUE, "FB": ORANGE, "FB+FF": AQUA}
for ph, g in d.groupby("phase", sort=False):
    ax.plot((g.time_ms - t0) / 1000, g.platform_roll - g.platform_roll.mean(), color=seg_col[ph], lw=1.1,
            label=f"Platform ({ph})")
ax.set_xlabel("Zaman (s)"); ax.set_ylabel("Roll sapması (°)")
ax.set_title("(a) 1 Hz, ±5° sarsıntı", fontsize=8, loc="left")
ax.legend(fontsize=5.8, ncol=2, loc="lower center", frameon=False, bbox_to_anchor=(0.5, -0.02))
ax.set_ylim(-12, 7)

ax = axs[1]
fr = ["0,5", "1", "2"]; fb = [0.35, 0.51, 0.62]; ff = [0.11, 0.19, 0.31]
x = np.arange(3); w = 0.36
ax.bar(x - w / 2 - 0.01, fb, w, color=ORANGE, label="FB")
ax.bar(x + w / 2 + 0.01, ff, w, color=AQUA, label="FB+FF")
for i in range(3):
    ax.text(x[i] + w / 2 + 0.01, ff[i] + 0.015, f"{ff[i]:.2f}", ha="center", fontsize=6)
ax.axhline(1.0, color=BLUE, lw=1, ls="--"); ax.text(2.45, 0.96, "KAPALI ≈1,00", ha="right", va="top", fontsize=6, color="#444")
ax.set_xticks(x, fr); ax.set_xlabel("Frekans (Hz)"); ax.set_ylabel("Platform / taban (std)")
ax.set_ylim(0, 1.05); ax.set_title("(b) Bastırma oranı", fontsize=8, loc="left")
ax.legend(fontsize=6, frameon=False, loc="upper left")

ax = axs[2]
tau = [0, 30, 65, 100, 140]; r = [0.25, 0.18, 0.21, 0.30, 0.45]
ax.plot(tau, r, color=AQUA, lw=1.5, marker="o", ms=4, label="FB+FF")
ax.axhline(0.51, color=ORANGE, lw=1, ls="--"); ax.text(140, 0.53, "yalnız FB 0,51", ha="right", fontsize=6, color="#444")
ax.annotate("0,18", (30, 0.18), xytext=(45, 0.10), fontsize=6, arrowprops=dict(arrowstyle="-", color="#777", lw=0.6))
ax.set_xlabel("τ (ms)"); ax.set_ylabel("Platform / taban (std)")
ax.set_ylim(0, 0.6); ax.set_title("(c) τ taraması, 1 Hz", fontsize=8, loc="left")
fig.tight_layout(w_pad=1.2)
fig.savefig(f"{OUT}/sekil4_sonuc.png", dpi=220, bbox_inches="tight"); plt.close(fig)

# ---- Şekil 2: pin şeması (mevcut PDF'ten kırpma) ----
import pymupdf
doc = pymupdf.open(sys.argv[3])
pg = doc[0]; r = pg.rect
clip = pymupdf.Rect(r.x0 + 0.06 * r.width, r.y0 + 0.235 * r.height, r.x1 - 0.06 * r.width, r.y0 + 0.60 * r.height)
pg.get_pixmap(dpi=220, clip=clip).save(f"{OUT}/sekil2_pin.png")
print("ok")
