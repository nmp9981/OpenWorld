# M7 채점 그림 (계획서 5.4절): 테스트가 남긴 M7_<시각>_series.csv 를 읽어 PNG 를 만든다.
# 실행: python plot_m7.py [series.csv 경로]
#       경로를 주지 않으면 docs/results 에서 가장 최근 M7_*_series.csv 를 쓴다.
# 출력: docs/results/figures/M7_<시각>_fig1_rsw.png, _fig2_passes.png
import csv
import glob
import os
import sys

import matplotlib
matplotlib.use("Agg")                      # 창 없이 파일로만 그림
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.normpath(os.path.join(HERE, "..", "results"))

CASES = [
    ("EGM_vs_SGP4", "O-1 수치(EGM 상수) − SGP4", "#c0392b"),
    ("WGS72_vs_SGP4", "O-2 수치(WGS-72 상수) − SGP4", "#2471a3"),
    ("WGS72_vs_SGP4_noDrag", "O-2 수치(WGS-72 상수) − SGP4(B* = 0)", "#229954"),
]
AXES = [("O1_R", "반지름 방향 R [km]"), ("O1_S", "진행 방향 S [km]"), ("O1_W", "궤도면 수직 W [km]")]
PASS_CASES = [("numerical", "수치(EGM) − SGP4", "#c0392b"), ("ut1", "UT1 − UTC = 0.9 s", "#2471a3"), ("polar", "극운동 0.3″", "#229954")]


def load(path):
    data = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            key = (row["series"], row["case"])
            data.setdefault(key, ([], []))
            data[key][0].append(float(row["x"]))
            data[key][1].append(float(row["y"]))
    return data


def fig_rsw(data, out):
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    for ax, (series, ylabel) in zip(axes, AXES):
        for case, label, color in CASES:
            x, y = data[(series, case)]
            ax.plot(x, y, color=color, lw=1.2, label=label)
        ax.axhline(0, color="#888888", lw=0.6)
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.3)
    axes[0].legend(loc="lower left", fontsize=9)
    axes[-1].set_xlabel("기점 뒤 시간 [h]")
    axes[-1].set_xticks(range(0, 25, 3))
    fig.suptitle("ISS: 수치 전파기(2체 + J2) − SGP4 위치 차 (SGP4 상태 기준 RSW)")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


def fig_passes(data, out):
    fig, axes = plt.subplots(1, 3, figsize=(12, 4), sharey=True)
    for ax, (series, title) in zip(axes, [("O3_dAOS", "AOS"), ("O3_dTCA", "TCA"), ("O3_dLOS", "LOS")]):
        width = 0.25
        for i, (case, label, color) in enumerate(PASS_CASES):
            x, y = data[(series, case)]
            ax.bar([v + (i - 1) * width for v in x], y, width=width, color=color, label=label)
        ax.axhline(0, color="#888888", lw=0.6)
        ax.set_title(title)
        ax.set_xlabel("통과 번호")
        ax.set_xticks(data[(series, "numerical")][0])
        ax.grid(alpha=0.3, axis="y")
    axes[0].set_ylabel("SGP4 기준 시각 차이 [s]")
    axes[0].legend(fontsize=9)
    fig.suptitle("지상국(36°N, 127°E, 고각 10°) 통과 시각 차이")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


def main():
    if len(sys.argv) >= 2:
        src = sys.argv[1]
    else:
        found = sorted(glob.glob(os.path.join(RESULTS, "M7_*_series.csv")))
        if not found: sys.exit("M7_*_series.csv 가 없음. M7 테스트를 먼저 실행할 것")
        src = found[-1]
    stamp = os.path.basename(src)[len("M7_"):-len("_series.csv")]
    data = load(src)
    fig_dir = os.path.join(RESULTS, "figures")
    os.makedirs(fig_dir, exist_ok=True)
    f1 = os.path.join(fig_dir, "M7_%s_fig1_rsw.png" % stamp)
    f2 = os.path.join(fig_dir, "M7_%s_fig2_passes.png" % stamp)
    fig_rsw(data, f1)
    fig_passes(data, f2)

    # 보고서용 통계: 각 비교의 R·W 진폭과 S 의 24 h 값
    for case, label, _ in CASES:
        r = data[("O1_R", case)][1]
        s = data[("O1_S", case)][1]
        w = data[("O1_W", case)][1]
        print("%s: R %.3f ~ %.3f, S %.3f ~ %.3f (24 h %.3f), W %.3f ~ %.3f km" % (label, min(r), max(r), min(s), max(s), s[-1], min(w), max(w)))
    print(f1)
    print(f2)


if __name__ == "__main__":
    main()
