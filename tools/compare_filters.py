"""Bir kayıt CSV'sinde iki filtreyi karşılaştırır (rapordaki T2 testi için).

Kullanım: python tools/compare_filters.py groundstation/logs/kayit.csv

Gerçek düzenekte kesin doğru açı bilinmez. Bu yüzden şunlar verilir:
gürültü (hareketsiz bölümde standart sapma), iki filtre arası fark ve hesap süresi.
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

_CPU_MHZ = 168.0
_STILL_DPS = 3.0
_STILL_WINDOW = 125  # 250 Hz'de 0,5 sn


def load(path: Path) -> list[dict]:
    with open(path, newline="", encoding="utf-8") as f:
        return [{key: (value if key == "phase" else float(value)) for key, value in row.items()}
                for row in csv.DictReader(f)]


def std(values: list[float]) -> float:
    if len(values) < 2:
        return float("nan")
    mean = sum(values) / len(values)
    return math.sqrt(sum((v - mean) ** 2 for v in values) / (len(values) - 1))


def still_ranges(rows: list[dict]) -> list[tuple[int, int]]:
    """Taban ve yükün neredeyse hiç dönmediği, en az 0,5 sn süren bölümler."""
    ranges = []
    for start in range(0, len(rows) - _STILL_WINDOW, _STILL_WINDOW):
        window = rows[start:start + _STILL_WINDOW]
        span_s = (window[-1]["time_ms"] - window[0]["time_ms"]) / 1000.0
        spread = max(r["platform_roll"] for r in window) - min(r["platform_roll"] for r in window)
        if span_s > 0 and spread / span_s < _STILL_DPS:
            ranges.append((start, start + _STILL_WINDOW))
    return ranges


def summarize(rows: list[dict]) -> dict:
    roll_sel = [r["platform_roll"] for r in rows]
    roll_alt = [r["alt_roll"] for r in rows]
    is_madg = [bool(r["filter_madgwick"]) for r in rows]
    roll_comp = [a if m else s for s, a, m in zip(roll_sel, roll_alt, is_madg)]
    roll_madg = [s if m else a for s, a, m in zip(roll_sel, roll_alt, is_madg)]
    still = still_ranges(rows)
    noise_comp = [std(roll_comp[a:b]) for a, b in still]
    noise_madg = [std(roll_madg[a:b]) for a, b in still]
    cycles_comp = [r["comp_cycles"] for r in rows if r["comp_cycles"] > 0]
    cycles_madg = [r["madgwick_cycles"] for r in rows if r["madgwick_cycles"] > 0]
    average = lambda values: sum(values) / len(values) if values else None
    return {
        "samples": len(rows),
        "still_windows": len(still),
        "noise_comp": average(noise_comp),
        "noise_madg": average(noise_madg),
        "difference_rms": math.sqrt(sum((c - m) ** 2 for c, m in zip(roll_comp, roll_madg)) / len(rows)),
        "comp_us": average(cycles_comp) / _CPU_MHZ if cycles_comp else None,
        "madg_us": average(cycles_madg) / _CPU_MHZ if cycles_madg else None,
    }


def _text(value, unit: str) -> str:
    return "olculemedi" if value is None else f"{value:.3f} {unit}"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    result = summarize(load(parser.parse_args().csv))
    print(f"Ornek sayisi: {result['samples']}, hareketsiz bolum: {result['still_windows']}")
    print(f"Gurultu (hareketsiz), tamamlayici: {_text(result['noise_comp'], 'derece')}")
    print(f"Gurultu (hareketsiz), Madgwick:    {_text(result['noise_madg'], 'derece')}")
    print(f"Iki filtre arasi fark (RMS):       {result['difference_rms']:.3f} derece")
    print(f"Hesap suresi, tamamlayici:         {_text(result['comp_us'], 'us')}")
    print(f"Hesap suresi, Madgwick:            {_text(result['madg_us'], 'us')}")


if __name__ == "__main__":
    main()
