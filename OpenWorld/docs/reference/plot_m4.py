# M4 채점 그림 (계획서 5.4절): 테스트가 남긴 M4_<시각>_series.csv 를 읽어 PNG 를 만든다.
# 실행: python plot_m4.py [series.csv 경로]
#       경로를 주지 않으면 docs/results 에서 가장 최근 M4_*_series.csv 를 쓴다.
# 출력: docs/results/figures/M4_<시각>_fig1~4.png
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")                      # 창 없이 파일로만 그림
import matplotlib.pyplot as plt

from matplotlib.ticker import FuncFormatter

plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]   # 한글은 맑은 고딕, 그리스 문자는 DejaVu Sans
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.normpath(os.path.join(HERE, "..", "results"))

# 정답지 표 8 (카이제곱 정확 분위수) 와 5장 멈춤 기준
NEES_LOWER, NEES_UPPER = 5.013886, 7.092733
STOP_RATIO = 1e-5
STATES = ["x", "y", "z", "vx", "vy", "vz"]


def exp_label(value, _pos):
    # 로그 축 눈금을 "1e-12" 같은 일반 문자로 쓴다 (맑은 고딕에 U+2212 가 없음)
    if value <= 0: return ""
    exponent = math.log10(value)
    if abs(exponent - round(exponent)) > 1e-9: return ""
    return "1e%d" % round(exponent)


LOG_LABEL = FuncFormatter(exp_label)


def load(path):
    # M4 는 같은 series 이름에 case 가 여럿(잡음 0 / k = 0 등)이라 (series, case) 로 묶는다
    data = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            key = (row["series"], row["case"])
            data.setdefault(key, ([], []))
            data[key][0].append(float(row["x"]))
            data[key][1].append(float(row["y"]))
    return data


def pass_groups(times, gap=10.0):
    """관측 시각 목록을 연속 구간(통과)별 번호 범위로 나눈다"""
    groups, start = [], 0
    for i in range(1, len(times) + 1):
        if i == len(times) or times[i] - times[i - 1] > gap + 1e-9:
            groups.append((start, i - 1)); start = i
    return groups


def fig_residuals(data, stamp, out):
    items = [("range", "ρ"), ("azimuth", "Az"), ("elevation", "El")]
    fig, axes = plt.subplots(3, 1, figsize=(11, 7.5), sharex=True)
    times = data[("M4 residual_norm range", "k0")][0]
    groups = pass_groups(times)
    for ax, (kind, label) in zip(axes, items):
        ts, ys = data[("M4 residual_norm " + kind, "k0")]
        ax.plot(range(len(ys)), ys, ".", ms=4)
        for lim in (3, -3):
            ax.axhline(lim, color="red", ls="--", lw=0.8)
        ax.axhline(0, color="gray", lw=0.8)
        for a, _b in groups[1:]:
            ax.axvline(a - 0.5, color="gray", ls=":", lw=0.8)
        rms = math.sqrt(sum(y * y for y in ys) / len(ys))
        ax.set_ylabel(f"{label} 잔차 / σ")
        ax.set_title(f"{label}: RMS {rms:.3f} (기대 약 1)", fontsize=9, loc="right")
        ax.set_ylim(-4.5, 4.5); ax.grid(True, alpha=0.3)
    for a, b in groups:
        axes[0].text((a + b) / 2, 3.6, f"{times[a]:.0f}~{times[b]:.0f} s", ha="center", fontsize=8)
    axes[-1].set_xlabel("관측 시각 번호 (점선 = 통과 경계)")
    fig.suptitle("M4-06·07 잡음 실행 k = 0 의 정규화 잔차 (마지막 반복, 132개 시각 × 3)")
    fig.tight_layout()
    path = os.path.join(out, f"M4_{stamp}_fig1_residuals.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_convergence(data, stamp, out):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5))
    for case, style in (("잡음 0", "o-"), ("잡음 실행 k = 0", "s--")):
        it, cost = data[("M4 iter cost", case)]
        _, ratio = data[("M4 iter step_ratio", case)]
        ax1.plot(it, cost, style, ms=5, label=case)
        ax2.plot(it, ratio, style, ms=5, label=case)
    ax1.axhline(390, color="gray", ls=":", lw=1, label="m − n = 390 (잡음 실행의 기대 J)")
    ax2.axhline(STOP_RATIO, color="red", ls="--", lw=1, label="멈춤 기준 1e-5")
    for ax in (ax1, ax2):
        ax.set_yscale("log"); ax.yaxis.set_major_formatter(LOG_LABEL)
        ax.set_xlabel("반복"); ax.grid(True, which="both", alpha=0.3); ax.legend(fontsize=8)
    ax1.set_ylabel("J (보정 전 상태에서)")
    ax2.set_ylabel("max |Δxᵢ| / √Pᵢᵢ")
    ax1.set_title("M4-09 반복마다 J")
    ax2.set_title("M4-09 반복마다 보정량 비율")
    fig.tight_layout()
    path = os.path.join(out, f"M4_{stamp}_fig2_convergence.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def chi2_6_pdf(x):
    # 자유도 6 카이제곱 밀도: x² e^(−x/2) / (2³ Γ(3)) = x² e^(−x/2) / 16
    return x * x * math.exp(-x / 2) / 16.0


def fig_nees(data, stamp, out):
    ks, nees = data[("M4 mc nees", "N100")]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))
    running, total = [], 0.0
    for i, v in enumerate(nees):
        total += v; running.append(total / (i + 1))
    ax1.plot(ks, nees, ".", ms=5, color="tab:blue", label="실행별 NEES")
    ax1.plot(ks, running, "-", color="tab:orange", lw=1.5, label=f"누적 평균 (최종 {running[-1]:.3f})")
    ax1.axhline(6, color="gray", ls=":", lw=1, label="기대 6")
    ax1.axhspan(NEES_LOWER, NEES_UPPER, color="green", alpha=0.12, label="평균 판정 구간 [5.014, 7.093]")
    ax1.set_xlabel("실행 번호 k (시드 20261213 + k)"); ax1.set_ylabel("NEES")
    ax1.set_title("M4-08 몬테카를로 100회"); ax1.grid(True, alpha=0.3); ax1.legend(fontsize=8)

    bins = [i * 1.0 for i in range(0, 21)]
    ax2.hist(nees, bins=bins, density=True, alpha=0.6, label="NEES 100개")
    xs = [i * 0.1 for i in range(1, 201)]
    ax2.plot(xs, [chi2_6_pdf(x) for x in xs], "r-", lw=1.5, label="χ²(6) 밀도")
    ax2.set_xlabel("NEES"); ax2.set_ylabel("밀도")
    ax2.set_title("NEES 분포 vs 자유도 6 카이제곱"); ax2.grid(True, alpha=0.3); ax2.legend(fontsize=8)
    fig.tight_layout()
    path = os.path.join(out, f"M4_{stamp}_fig3_nees.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_normalized_errors(data, stamp, out):
    fig, ax = plt.subplots(figsize=(10, 4.5))
    for i, name in enumerate(STATES):
        _, zs = data[("M4 mc norm_err " + name, "N100")]
        jitter = [i + 0.25 * ((k % 9) - 4) / 4 for k in range(len(zs))]
        ax.plot(jitter, zs, ".", ms=4, alpha=0.7)
        ms = sum(z * z for z in zs) / len(zs)
        ax.text(i, 3.55, f"평균 제곱 {ms:.2f}", ha="center", fontsize=8)
    for lim in (3, -3):
        ax.axhline(lim, color="red", ls="--", lw=0.8)
    ax.axhline(0, color="gray", lw=0.8)
    ax.set_xticks(range(6)); ax.set_xticklabels(STATES)
    ax.set_ylim(-4, 4); ax.set_ylabel("(x̂ᵢ − xᵢ) / √Pᵢᵢ")
    ax.set_title("몬테카를로 100회의 정규화 추정 오차 (점선 ±3, 기대 평균 제곱 1)")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    path = os.path.join(out, f"M4_{stamp}_fig4_normalized_errors.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def main():
    if len(sys.argv) >= 2:
        src = sys.argv[1]
    else:
        found = sorted(glob.glob(os.path.join(RESULTS, "M4_*_series.csv")))
        if not found: sys.exit("M4_*_series.csv 가 없음. M4 테스트를 먼저 실행할 것")
        src = found[-1]
    stamp = os.path.basename(src)[len("M4_"):-len("_series.csv")]
    out = os.path.join(RESULTS, "figures")
    os.makedirs(out, exist_ok=True)
    data = load(src)
    for make in (fig_residuals, fig_convergence, fig_nees, fig_normalized_errors):
        print(make(data, stamp, out))


if __name__ == "__main__":
    main()
