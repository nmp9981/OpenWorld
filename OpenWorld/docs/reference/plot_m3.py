# M3 채점 그림 (계획서 5.4절): 테스트가 남긴 M3_<시각>_series.csv 를 읽어 PNG 를 만든다.
# 실행: python plot_m3.py [series.csv 경로]
#       경로를 주지 않으면 docs/results 에서 가장 최근 M3_*_series.csv 를 쓴다.
# 출력: docs/results/figures/M3_<시각>_fig1~2.png
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")                      # 창 없이 파일로만 그림
import matplotlib.pyplot as plt

from matplotlib.ticker import FuncFormatter

plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]   # 한글은 맑은 고딕, 그리스 문자(ρ, φ)는 DejaVu Sans
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.normpath(os.path.join(HERE, "..", "results"))

# 정답지 표 3·4 의 기준 시각 [s]
CASE1_TIME = 13150.0
TCA_TIME = 13202.1508686857


def exp_label(value, _pos):
    # 로그 축 눈금을 "1e-12" 같은 일반 문자로 쓴다 (plot_m1.py 와 같은 이유: 맑은 고딕에 U+2212 가 없음)
    if value <= 0: return ""
    exponent = math.log10(value)
    if abs(exponent - round(exponent)) > 1e-9: return ""
    return "1e%d" % round(exponent)


LOG_LABEL = FuncFormatter(exp_label)


def load(path):
    data = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            key = row["series"]                 # M3 는 시계열마다 case 가 하나라 series 이름만으로 찾는다
            data.setdefault(key, ([], []))
            data[key][0].append(float(row["x"]))
            data[key][1].append(float(row["y"]))
    return data


def fig_pass(data, stamp, out):
    items = [("M3 pass elevation_deg", "고각 El [°]"), ("M3 pass azimuth_deg", "방위각 Az [°]"),
             ("M3 pass range_km", "거리 ρ [km]"), ("M3 pass range_rate_kms", "거리변화율 dρ/dt [km/s]")]
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.5), sharex=True)
    for ax, (series, label) in zip(axes.flat, items):
        xs, ys = data[series]
        ax.plot(xs, ys, ".-", ms=3, lw=0.8)
        ax.axvline(CASE1_TIME, color="tab:orange", ls="--", lw=1, label="CASE-1 (13150 s)")
        ax.axvline(TCA_TIME, color="tab:red", ls=":", lw=1, label="TCA (13202.15 s)")
        ax.set_ylabel(label); ax.grid(True, alpha=0.3)
    axes[1][1].axhline(0.0, color="gray", lw=0.8)
    axes[0][0].axhline(0.0, color="gray", lw=0.8)
    for ax in axes[1]:
        ax.set_xlabel("시각 t [s]")
    axes[0][0].legend(fontsize=8)
    fig.suptitle("세 번째 통과의 관측량 (ORB-A, 지상국 36°N 127°E, 10 s 간격)")
    fig.tight_layout()
    path = os.path.join(out, f"M3_{stamp}_fig1_pass.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_roundtrip(data, stamp, out):
    xs, ys = data["M3-02 lat_err_rad"]
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.plot(xs, [y if y > 0 else math.nan for y in ys], "o", ms=4, label="위도 왕복 오차 (경도 8 × 고도 4 중 최대)")
    zero = [x for x, y in zip(xs, ys) if y == 0]
    ax.plot(zero, [3e-23] * len(zero), "x", color="gray", ms=5, label="오차 0 (로그 축 아래 끝에 표시)")
    ax.axhline(1e-12, color="red", ls="--", lw=1, label="허용오차 1e-12 rad")
    ax.set_yscale("log"); ax.yaxis.set_major_formatter(LOG_LABEL)
    ax.set_ylim(1e-23, 1e-11)
    ax.set_xlabel("위도 φ [°]"); ax.set_ylabel("|φ 왕복 - φ 입력| [rad]")
    ax.set_title("M3-02 측지 → ECEF → 측지 왕복 (위도별 최대)")
    ax.grid(True, which="both", alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout()
    path = os.path.join(out, f"M3_{stamp}_fig2_roundtrip.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def main():
    if len(sys.argv) >= 2:
        src = sys.argv[1]
    else:
        found = sorted(glob.glob(os.path.join(RESULTS, "M3_*_series.csv")))
        if not found: sys.exit("M3_*_series.csv 가 없음. M3 테스트를 먼저 실행할 것")
        src = found[-1]
    stamp = os.path.basename(src)[len("M3_"):-len("_series.csv")]
    out = os.path.join(RESULTS, "figures")
    os.makedirs(out, exist_ok=True)
    data = load(src)
    for make in (fig_pass, fig_roundtrip):
        print(make(data, stamp, out))


if __name__ == "__main__":
    main()
