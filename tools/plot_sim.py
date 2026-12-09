"""build/sim_output.csv dosyasından karşılaştırma grafiği çizer."""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
rows = np.genfromtxt(ROOT / "build" / "sim_output.csv", delimiter=",", names=True, dtype=None,
                     encoding="utf-8")
t = rows["t_s"]

fig, ax = plt.subplots(figsize=(10, 4.2))
ax.plot(t, rows["base_deg"], color="#4f7ea3", lw=1, label="Taban")
ax.plot(t, rows["platform_deg"], color="#e0661b", lw=1.6, label="Yük (gerçek)")
for name in dict.fromkeys(rows["mode"]):
    mask = rows["mode"] == name
    steady = mask & (t > t[mask][0] + 3)
    rms = np.sqrt(np.mean(rows["platform_deg"][steady] ** 2))
    ax.axvline(t[mask][0], color="#999999", lw=0.8, ls="--")
    ax.text(t[mask][0] + 0.15, 12.4, f"{name}\nRMS {rms:.2f}°", va="top", fontsize=9)
ax.set(xlabel="Zaman (s)", ylabel="Roll açısı (°)", ylim=(-13, 13), xlim=(t[0], t[-1]),
       title="Benzetim: aynı sarsıntıda üç mod (ölçüm değildir)")
ax.grid(alpha=0.3)
ax.legend(loc="lower right")
fig.tight_layout()
fig.savefig(ROOT / "build" / "sim_karsilastirma.png", dpi=130)
