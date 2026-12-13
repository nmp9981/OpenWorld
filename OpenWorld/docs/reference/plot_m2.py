# M2 채점 그림 (계획서 5.4절): 테스트가 남긴 M2_<시각>_series.csv 를 읽어 PNG 를 만든다.
# 실행: python plot_m2.py [series.csv 경로]
#       경로를 주지 않으면 docs/results 에서 가장 최근 M2_*_series.csv 를 쓴다.
# 출력: docs/results/figures/M2_<시각>_fig1~4.png
# 각은 테스트가 rad, 시각은 s 로 기록한다. 그림에서는 °, 일로 바꾼다.
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")                      # 창 없이 파일로만 그림
import matplotlib.pyplot as plt

from matplotlib.ticker import FuncFormatter

plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]   # 한글은 맑은 고딕, 맑은 고딕에 없는 그리스 문자(Ω, ω)는 DejaVu Sans
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.normpath(os.path.join(HERE, "..", "results"))
DEG = 180.0 / math.pi
DAY = 86400.0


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
            key = (row["series"], row["case"])
            data.setdefault(key, ([], []))
            data[key][0].append(float(row["x"]))
            data[key][1].append(float(row["y"]))
    return data


def cases_of(data, series):
    names = []
    for s, c in data:
        if s == series and c not in names:
            names.append(c)
    return names


def deviation_from_line(ts, ys, rate):
    # 기울기 rate 인 직선을 표본의 평균점에 맞춰 그었을 때, 각 표본이 그 직선에서 벗어난 양.
    # 점들이 오른쪽으로 올라가면 수치 기울기가 rate 보다 크다는 뜻이다.
    t_mean = sum(ts) / len(ts)
    y_mean = sum(ys) / len(ys)
    return [y - (y_mean + rate * (t - t_mean)) for t, y in zip(ts, ys)]


def fig_secular(data, stamp, out):
    panels = [("raan", "Ω", ["ORB-A", "ORB-B", "ORB-C"]), ("argp", "ω", ["ORB-B", "ORB-C"])]
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.8))
    for ax, (key, symbol, orbits) in zip(axes, panels):
        for name in orbits:
            ts, ys = data[(f"M2-05 {key}_node", name)]
            rate = data[(f"M2-05 {key}_theory_rate", name)][1][0]
            dev = deviation_from_line(ts, ys, rate)
            ax.plot([t / DAY for t in ts], [d * DEG for d in dev], ".-", ms=3, lw=0.6,
                    label=f"{name} (해석 {rate * DEG * DAY:+.4f}°/일)")
        ax.axhline(0.0, color="gray", lw=0.8)
        ax.set_xlabel("시각 [일]"); ax.set_ylabel(f"승교점 {symbol} - 1차 해석 직선 [°]")
        ax.set_title(f"{symbol} 변화율: 수치 표본이 해석 기울기에서 벗어난 양")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.suptitle("M2-05 영년율 (RK4 dt = 5 s, 해석값은 시간평균 요소)")
    fig.tight_layout()
    path = os.path.join(out, f"M2_{stamp}_fig1_secular_rates.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_sso(data, stamp, out):
    ts, ys = data[("M2-08 raan_node", "SSO-700")]
    sun = data[("M2-08 sun_rate", "SSO-700")][1][0]
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.8))
    days = [t / DAY for t in ts]
    axes[0].plot(days, [(y - ys[0]) * DEG for y in ys], ".", ms=3, label="수치 승교점 Ω")
    axes[0].plot([0, days[-1]], [0, sun * DEG * ts[-1]], "r--", lw=1, label=f"태양 {sun * DEG * DAY:.6f}°/일")
    axes[0].set_ylabel("Ω - Ω(첫 승교점) [°]"); axes[0].set_title("궤도면 회전")
    dev = deviation_from_line(ts, ys, sun)
    axes[1].plot(days, [d * DEG for d in dev], ".-", ms=3, lw=0.6)
    axes[1].axhline(0.0, color="gray", lw=0.8)
    axes[1].set_ylabel("Ω - 태양 기울기 직선 [°]"); axes[1].set_title("태양 기울기에서 벗어난 양")
    for ax in axes:
        ax.set_xlabel("시각 [일]"); ax.grid(True, alpha=0.3)
    axes[0].legend(fontsize=8)
    fig.suptitle("M2-08 태양동기 궤도 SSO-700 (10일, RK4 dt = 5 s)")
    fig.tight_layout()
    path = os.path.join(out, f"M2_{stamp}_fig2_sun_synchronous.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_critical(data, stamp, out):
    labels = {"i_c-1": "i_c - 1° (62.43°)", "i_c": "i_c (63.43°)", "i_c+1": "i_c + 1° (64.43°)"}
    fig, ax = plt.subplots(figsize=(7.5, 4.8))
    for name in ["i_c-1", "i_c", "i_c+1"]:
        ts, ys = data[("M2-10 argp_node", name)]
        ax.plot([t / DAY for t in ts], [(y - ys[0]) * DEG for y in ys], ".-", ms=3, lw=0.6, label=labels[name])
    ax.axhline(0.0, color="gray", lw=0.8)
    ax.set_xlabel("시각 [일]"); ax.set_ylabel("ω - ω(첫 승교점) [°]")
    ax.set_title("M2-10 임계 경사각 앞뒤의 근지점 이동 (CRIT-B)")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout()
    path = os.path.join(out, f"M2_{stamp}_fig3_critical_inclination.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_invariants(data, stamp, out):
    items = [("M2-11 energy_rel", "수정 에너지 상대 변동"), ("M2-12 hz_rel", "극축 각운동량 h_z 상대 변동")]
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.8), sharey=True)
    for ax, (series, title) in zip(axes, items):
        for name in cases_of(data, series):
            xs, ys = data[(series, name)]
            ax.plot([x / 3600 for x in xs], [y if y > 0 else math.nan for y in ys], lw=0.8, label=name)
        ax.axhline(1e-10, color="red", ls="--", lw=1, label="허용오차 1e-10")
        ax.set_yscale("log"); ax.yaxis.set_major_formatter(LOG_LABEL)
        ax.set_xlabel("시각 [h]"); ax.set_title(title)
        ax.grid(True, which="both", alpha=0.3)
    axes[0].legend(fontsize=8)
    fig.suptitle("M2-11·12 보존량 (RK4 dt = 3 s, 1일, 60 s 간격)")
    fig.tight_layout()
    path = os.path.join(out, f"M2_{stamp}_fig4_invariants.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def main():
    if len(sys.argv) >= 2:
        src = sys.argv[1]
    else:
        found = sorted(glob.glob(os.path.join(RESULTS, "M2_*_series.csv")))
        if not found: sys.exit("M2_*_series.csv 가 없음. M2 테스트를 먼저 실행할 것")
        src = found[-1]
    stamp = os.path.basename(src)[len("M2_"):-len("_series.csv")]
    out = os.path.join(RESULTS, "figures")
    os.makedirs(out, exist_ok=True)
    data = load(src)
    for make in (fig_secular, fig_sso, fig_critical, fig_invariants):
        print(make(data, stamp, out))


if __name__ == "__main__":
    main()
