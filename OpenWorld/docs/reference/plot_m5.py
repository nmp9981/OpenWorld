# M5 채점 그림 (계획서 5.4절): 테스트가 남긴 M5_<시각>_series.csv 를 읽어 PNG 를 만들고 보고서용 통계를 출력한다.
# 실행: python plot_m5.py [series.csv 경로]
#       경로를 주지 않으면 docs/results 에서 가장 최근 M5_*_series.csv 를 쓴다.
# 출력: docs/results/figures/M5_<시각>_fig1~3.png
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

# 정답지 표 6 (카이제곱 정확 분위수)
NEES_LOWER, NEES_UPPER = 5.013886, 7.092733
NIS3_9973 = 14.156         # 자유도 3 카이제곱 99.73% 분위수 (갱신 하나의 NIS)
NEES6_9973 = 20.062        # 자유도 6 카이제곱 99.73% 분위수


def exp_label(value, _pos):
    # 로그 축 눈금을 "1e-1" 같은 일반 문자로 쓴다 (맑은 고딕에 U+2212 가 없음)
    if value <= 0: return ""
    exponent = math.log10(value)
    if abs(exponent - round(exponent)) > 1e-9: return ""
    return "1e%d" % round(exponent)


def load(path):
    data = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            key = (row["series"], row["case"])
            data.setdefault(key, ([], []))
            data[key][0].append(float(row["x"]))
            data[key][1].append(float(row["y"]))
    return data


def chi2_6_pdf(x):
    # 자유도 6 카이제곱 밀도: x² e^(−x/2) / 16
    return x * x * math.exp(-x / 2) / 16.0


def chi2_6_cdf(x):
    # 자유도 6: 1 − e^(−x/2) (1 + x/2 + x²/8)
    return 1.0 - math.exp(-x / 2) * (1 + x / 2 + x * x / 8)


def ks_statistic(values, cdf):
    """콜모고로프-스미르노프 D = max |경험 분포 − 이론 분포|"""
    xs = sorted(values)
    n = len(xs)
    d = 0.0
    for i, x in enumerate(xs):
        f = cdf(x)
        d = max(d, abs((i + 1) / n - f), abs(f - i / n))
    return d


def pass_groups(times, gap=10.0):
    groups, start = [], 0
    for i in range(1, len(times) + 1):
        if i == len(times) or times[i] - times[i - 1] > gap + 1e-9:
            groups.append((start, i - 1)); start = i
    return groups


def fig_nis(data, stamp, out):
    ts, nis = data[("M5 nis", "k0")]
    fig, ax = plt.subplots(figsize=(12, 4.5))
    groups = pass_groups(ts)
    # 통과 4회를 이어 붙여 가로축을 갱신 번호로 쓴다 (통과 사이 공백 15시간을 없애려고)
    for g, (a, b) in enumerate(groups):
        idx = list(range(a, b + 1))
        mean = sum(nis[a:b + 1]) / (b - a + 1)
        ax.plot(idx, nis[a:b + 1], ".-", ms=4, lw=0.6, label=f"통과 {g + 1}: {ts[a]:.0f}~{ts[b]:.0f} s, 평균 {mean:.2f}")
        if g > 0: ax.axvline(a - 0.5, color="gray", lw=0.6)
    ax.axhline(3, color="gray", ls=":", lw=1, label="기대 3")
    ax.axhline(NIS3_9973, color="red", ls="--", lw=0.8, label=f"χ²(3) 99.73% 분위수 {NIS3_9973}")
    ax.set_xlabel("갱신 번호 (세로선 = 통과 경계)"); ax.set_ylabel("NIS")
    ax.set_title(f"M5-07 잡음 실행 k = 0 의 갱신별 NIS (합 {sum(nis):.2f}, 판정 구간 [316.88, 485.78])")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8, loc="upper right")
    fig.tight_layout()
    path = os.path.join(out, f"M5_{stamp}_fig1_nis.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_nees(data, stamp, out):
    ks, nees = data[("M5 mc nees", "scale0.03")]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5))
    running, total = [], 0.0
    for i, v in enumerate(nees):
        total += v; running.append(total / (i + 1))
    ax1.plot(ks, nees, ".", ms=5, color="tab:blue", label="실행별 NEES")
    ax1.plot(ks, running, "-", color="tab:orange", lw=1.5, label=f"누적 평균 (최종 {running[-1]:.3f})")
    ax1.axhline(6, color="gray", ls=":", lw=1, label="기대 6")
    ax1.axhspan(NEES_LOWER, NEES_UPPER, color="green", alpha=0.12, label="평균 판정 구간 [5.014, 7.093]")
    ax1.set_xlabel("실행 번호 k (시드 20261216 + k)"); ax1.set_ylabel("NEES")
    ax1.set_title("M5-08 몬테카를로 100회 (P₀ 0.03배)"); ax1.grid(True, alpha=0.3); ax1.legend(fontsize=8)

    bins = [i * 1.0 for i in range(0, 21)]
    ax2.hist(nees, bins=bins, density=True, alpha=0.6, label="NEES 100개")
    xs = [i * 0.1 for i in range(1, 201)]
    ax2.plot(xs, [chi2_6_pdf(x) for x in xs], "r-", lw=1.5, label="χ²(6) 밀도")
    ax2.set_xlabel("NEES"); ax2.set_ylabel("밀도")
    ax2.set_title("NEES 분포 vs 자유도 6 카이제곱"); ax2.grid(True, alpha=0.3); ax2.legend(fontsize=8)
    fig.tight_layout()
    path = os.path.join(out, f"M5_{stamp}_fig2_nees.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_scales(data, stamp, out):
    fig, ax = plt.subplots(figsize=(10, 4.5))
    for i, (case, label) in enumerate((("scale0.03", "0.03배 (30 m, 3 cm/s)"), ("scale0.1", "0.1배 (100 m, 10 cm/s)"), ("scale1", "1배 (1 km, 1 m/s)"))):
        _, nees = data[("M5 mc nees", case)]
        jitter = [i + 0.3 * ((k % 11) - 5) / 5 for k in range(len(nees))]
        ax.plot(jitter, nees, ".", ms=4, alpha=0.7)
        mean = sum(nees) / len(nees)
        over = sum(1 for v in nees if v > NEES6_9973)
        ax.text(i, 2.5e8, f"평균 {mean:.3g}\n{NEES6_9973} 초과 {over}회", ha="center", fontsize=8)
    ax.axhline(6, color="gray", ls=":", lw=1, label="기대 6")
    ax.axhline(NEES6_9973, color="red", ls="--", lw=0.8, label=f"χ²(6) 99.73% 분위수 {NEES6_9973}")
    ax.set_yscale("log"); ax.set_ylim(0.1, 3e9)
    ax.yaxis.set_major_formatter(FuncFormatter(exp_label))
    ax.set_xticks(range(3)); ax.set_xticklabels(["0.03배 (판정)", "0.1배", "1배"])
    ax.set_xlabel("사전 공분산 P₀ 배율"); ax.set_ylabel("t_f 의 NEES (로그 축)")
    ax.set_title("관찰 O-1: P₀ 배율별 EKF NEES (각 100회, 같은 시드)")
    ax.grid(True, alpha=0.3, which="both"); ax.legend(fontsize=8, loc="lower right")
    fig.tight_layout()
    path = os.path.join(out, f"M5_{stamp}_fig3_prior_scale.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def stats(data):
    ts, nis = data[("M5 nis", "k0")]
    print(f"[k0 NIS] 합 {sum(nis):.4f}, 최대 {max(nis):.3f} (t = {ts[nis.index(max(nis))]:.0f} s), "
          f"{NIS3_9973} 초과 {sum(1 for v in nis if v > NIS3_9973)}개 / {len(nis)} (기대 {len(nis) * 0.0027:.2f})")
    mean = sum(nis) / len(nis)
    print(f"[k0 NIS] 평균 {mean:.4f}, 표본 분산 {sum((v - mean) ** 2 for v in nis) / (len(nis) - 1):.3f} (기대 6)")
    for case in ("scale0.03", "scale0.1", "scale1"):
        _, nees = data[("M5 mc nees", case)]
        _, sums = data[("M5 mc nis_sum", case)]
        n = len(nees)
        m = sum(nees) / n
        var = sum((v - m) ** 2 for v in nees) / (n - 1)
        srt = sorted(nees)
        ms = sum(sums) / n
        vs = sum((v - ms) ** 2 for v in sums) / (n - 1)
        print(f"[{case}] NEES 평균 {m:.4f}, 표본 분산 {var:.4g} (기대 12), 중앙값 {(srt[49] + srt[50]) / 2:.4g} (기대 5.348), "
              f"최대 {srt[-1]:.4g} (k = {nees.index(srt[-1])}), {NEES6_9973} 초과 {sum(1 for v in nees if v > NEES6_9973)}회, "
              f"KS D {ks_statistic(nees, chi2_6_cdf):.4f} (5% 임계 0.136)")
        print(f"[{case}] 실행별 NIS 합 평균 {ms:.3f} (기대 396), 표본 분산 {vs:.1f} (기대 792), "
              f"구간 [316.88, 485.78] 밖 {sum(1 for v in sums if v < 316.8784 or v > 485.7810)}회")
        if case == "scale0.03":
            se = math.sqrt(12 / n)
            print(f"[{case}] 평균 NEES 의 (평균 − 6)/표준오차 = {(m - 6) / se:.3f}, 최댓값 뺀 평균 {(sum(nees) - srt[-1]) / (n - 1):.4f}")


def main():
    if len(sys.argv) >= 2:
        src = sys.argv[1]
    else:
        found = sorted(glob.glob(os.path.join(RESULTS, "M5_*_series.csv")))
        if not found: sys.exit("M5_*_series.csv 가 없음. M5 테스트를 먼저 실행할 것")
        src = found[-1]
    stamp = os.path.basename(src)[len("M5_"):-len("_series.csv")]
    out = os.path.join(RESULTS, "figures")
    os.makedirs(out, exist_ok=True)
    data = load(src)
    for make in (fig_nis, fig_nees, fig_scales):
        print(make(data, stamp, out))
    stats(data)


if __name__ == "__main__":
    main()
