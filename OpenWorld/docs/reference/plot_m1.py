# M1 채점 그림 (계획서 5.4절): 테스트가 남긴 <모듈>_<시각>_series.csv 를 읽어 PNG 를 만든다.
# 실행: python plot_m1.py [series.csv 경로]
#       경로를 주지 않으면 docs/results 에서 가장 최근 M1_*_series.csv 를 쓴다.
# 출력: docs/results/figures/M1_<시각>_fig1~3.png
import csv
import glob
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")                      # 창 없이 파일로만 그림
import matplotlib.pyplot as plt

from matplotlib.ticker import FuncFormatter, NullFormatter

plt.rcParams["font.family"] = "Malgun Gothic"   # 한글 축 이름
plt.rcParams["axes.unicode_minus"] = False

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.normpath(os.path.join(HERE, "..", "results"))


def exp_label(value, _pos):
    # 로그 축 눈금을 "1e-12" 같은 일반 문자로 쓴다.
    # 기본 눈금(10^-12 수식)은 맑은 고딕에 없는 마이너스 기호(U+2212)를 써서 깨진다.
    if value <= 0: return ""
    exponent = math.log10(value)
    if abs(exponent - round(exponent)) > 1e-9: return ""
    return "1e%d" % round(exponent)


LOG_LABEL = FuncFormatter(exp_label)


def plain_label(value, _pos):
    return "%g" % value


def load(path):
    data = {}
    with open(path, encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            key = (row["series"], row["case"])
            data.setdefault(key, ([], []))
            data[key][0].append(float(row["x"]))
            data[key][1].append(float(row["y"]))
    return data


def positive(ys):
    # 로그 축에 0 을 그릴 수 없으므로 0 은 빈 점으로 둔다
    return [y if y > 0 else math.nan for y in ys]


def cases_of(data, series):
    names = []
    for s, c in data:
        if s == series and c not in names:
            names.append(c)
    return names


def fig_position(data, stamp, out):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), sharey=True)
    for ax, integ in zip(axes, ["RK4 dt=3s", "RK45 rtol=1e-12"]):
        for c in cases_of(data, "M1-05 position_error_km"):
            if not c.endswith(integ): continue
            xs, ys = data[("M1-05 position_error_km", c)]
            ax.plot([x / 3600 for x in xs], positive([y * 1000 for y in ys]), label=c.split()[0], lw=1)
        ax.axhline(1.0, color="red", ls="--", lw=1, label="허용오차 1 m")
        ax.set_yscale("log"); ax.yaxis.set_major_formatter(LOG_LABEL)
        ax.set_xlabel("시각 [h]"); ax.set_title(integ)
        ax.grid(True, which="both", alpha=0.3); ax.legend()
    axes[0].set_ylabel("해석해 대비 위치 오차 [m]")
    fig.suptitle("M1-05 위치 오차 (60 s 간격)")
    fig.tight_layout()
    path = os.path.join(out, f"M1_{stamp}_fig1_position_error.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_invariants(data, stamp, out):
    items = [("M1-06 energy_rel", "비에너지 상대 변동"), ("M1-07 angmom_rel", "각운동량 상대 변동"),
             ("M1-08 ecc_abs", "이심률 벡터 절대 변동")]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5), sharey=True)
    for ax, (series, title) in zip(axes, items):
        for c in cases_of(data, series):
            xs, ys = data[(series, c)]
            style = "-" if "RK4" in c and "RK45" not in c else ":"
            ax.plot([x / 3600 for x in xs], positive(ys), style, lw=1, label=c)
        ax.axhline(1e-10, color="red", ls="--", lw=1, label="허용오차 1e-10")
        ax.set_yscale("log"); ax.yaxis.set_major_formatter(LOG_LABEL)
        ax.set_xlabel("시각 [h]"); ax.set_title(title)
        ax.grid(True, which="both", alpha=0.3)
    axes[0].legend(fontsize=7)
    fig.suptitle("M1-06·07·08 보존량 변동 (실선 RK4, 점선 RK45)")
    fig.tight_layout()
    path = os.path.join(out, f"M1_{stamp}_fig2_invariants.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def fig_order(data, stamp, out):
    theory = {"ExplicitEuler": 1, "VelocityVerlet": 2, "RK4": 4}
    fig, ax = plt.subplots(figsize=(7, 5))
    for c in cases_of(data, "M1-09 error_km_vs_dt"):
        xs, ys = data[("M1-09 error_km_vs_dt", c)]
        line, = ax.loglog(xs, ys, "o-", label=c)
        # 이론 기울기 기준선: 가장 작은 dt 점을 지나게 그린다
        p = theory.get(c)
        if p:
            x0, y0 = xs[-1], ys[-1]
            ax.loglog([x0, xs[0]], [y0, y0 * (xs[0] / x0) ** p], "--", color=line.get_color(), lw=0.8,
                      label=f"기울기 {p} 기준선")
    ax.xaxis.set_major_formatter(FuncFormatter(plain_label)); ax.yaxis.set_major_formatter(LOG_LABEL)
    ax.set_xticks([1.875, 3.75, 7.5, 15]); ax.xaxis.set_minor_formatter(NullFormatter())
    ax.set_xlabel("스텝 dt [s]"); ax.set_ylabel("1주기 후 위치 오차 [km]")
    ax.set_title("M1-09 수렴 차수 (ORB-B, t = T)")
    ax.grid(True, which="both", alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout()
    path = os.path.join(out, f"M1_{stamp}_fig3_convergence.png")
    fig.savefig(path, dpi=120); plt.close(fig)
    return path


def main():
    if len(sys.argv) >= 2:
        src = sys.argv[1]
    else:
        found = sorted(glob.glob(os.path.join(RESULTS, "M1_*_series.csv")))
        if not found: sys.exit("M1_*_series.csv 가 없음. M1 테스트를 먼저 실행할 것")
        src = found[-1]
    stamp = os.path.basename(src)[len("M1_"):-len("_series.csv")]
    out = os.path.join(RESULTS, "figures")
    os.makedirs(out, exist_ok=True)
    data = load(src)
    for path in (fig_position(data, stamp, out), fig_invariants(data, stamp, out), fig_order(data, stamp, out)):
        print(path)


if __name__ == "__main__":
    main()
