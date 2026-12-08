"""Plot all runs including fallback cases. Read native samples, not ideal paths."""

from pathlib import Path
import json
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle
from rolling_report import audit, write
from rolling_batch import ARMS


def classify(observed, first, early):
    if early:
        return "early"
    if observed is None:
        return "unseen"
    return "later" if observed > first else "rejected"


def timeline(r):
    q = json.loads(Path(f"S8-FOT-{r['seed']}.json").read_text())
    first = next((p for p in q["plans"] if p["t"] >= q["appeared"]), None)
    seen = next((p for p in q["plans"] if p["centre"]), None)
    return dict(
        seed=r["seed"],
        appearance=q["appeared"],
        first_request=first["t"] if first else None,
        scan_time=first["t"] - first["age"]
        if first and first["age"] is not None
        else None,
        detected=r["observed"],
        remaining_s_m=seen["centre"][0] - seen["state"][0] if seen else None,
        selection=r["chosen"],
        closest=r["closest"],
        classification=classify(
            r["observed"], first["t"] if first else None, r["early"]
        ),
    )


def plot(rows):
    colors = ["#375aa4", "#bb522d", "#007d70"]
    names = ["MPPI", "RPP", "RPP + Frenet"]
    navy = "#122844"
    plt.rcParams.update(
        {
            "font.family": "Noto Sans CJK JP",
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": "#c5d3df",
            "text.color": navy,
            "axes.labelcolor": navy,
            "axes.titlecolor": navy,
            "axes.unicode_minus": False,
            "xtick.color": "#53667d",
            "ytick.color": "#53667d",
        }
    )
    fig, axs = plt.subplots(2, 2, figsize=(12, 8.5))
    fig.subplots_adjust(
        left=0.09, right=0.965, bottom=0.16, top=0.81, wspace=0.2, hspace=0.42
    )
    fig.text(
        0.06,
        0.936,
        "MOVEIT    /    연구 3      +      공항 Gazebo 주행 비교",
        size=13,
        color=colors[2],
        weight="bold",
    )
    fig.text(
        0.06,
        0.873,
        "가방을 지날 때, 얼마나 빠르게 얼마나 가까이 움직였나?",
        size=22,
        weight="bold",
    )
    for j, (s, label) in enumerate([(2, "사전 배치"), (8, "주행 중 등장")]):
        scene = [r for r in rows if r["scene"] == s]
        seeds = sorted(set(r["seed"] for r in scene))
        for i, (metric, unit, title) in enumerate(
            [("seconds", "초", "도착 시간"), ("gap", "cm", "가방과의 최소 간격")]
        ):
            ax = axs[i, j]
            ax.set_title(f"{label}   ·   {title} ({unit})", loc="left", weight="bold")
            ax.set_xticks(range(3), names)
            ax.grid(axis="y", alpha=0.2)
            ax.set_xlim(-0.25, 2.25)
            for k in seeds:
                trio = [
                    next((r for r in scene if r["arm"] == a and r["seed"] == k), None)
                    for a in ARMS
                ]
                vals = [
                    r[metric] * (100 if i else 1)
                    if r and (i or r["success"])
                    else float("nan")
                    for r in trio
                ]
                ax.plot(range(3), vals, lw=0.9, color="#bcc8d6", alpha=0.67, zorder=1)
                for l, (r, v) in enumerate(zip(trio, vals)):
                    if r is None:
                        continue
                    ax.scatter(
                        l,
                        v,
                        s=30,
                        edgecolor=colors[l],
                        facecolor="white" if l == 2 and not r["early"] else colors[l],
                        alpha=0.85,
                        zorder=2,
                    )
            for l, a in enumerate(ARMS):
                data = [
                    r[metric] * (100 if i else 1)
                    for r in scene
                    if r["arm"] == a and (i or r["success"])
                ]
                if not data:
                    continue
                mean = sum(data) / len(data)
                ax.plot([l - 0.09, l + 0.09], [mean, mean], lw=2.8, color=navy)
                ax.annotate(
                    f"{mean:.2f}" if not i else f"{mean:.1f}",
                    (l + 0.11, mean),
                    va="center",
                    size=10,
                    weight="bold",
                )
    fig.text(
        0.06,
        0.075,
        "가는 선은 같은 가방 위치의 세 주행을 연결한다. 짧은 가로선과 숫자는 평균이다. 시간은 도착한 주행에 한정한다.",
        size=11,
    )
    fig.text(
        0.06,
        0.036,
        "빈 원은 최근접 시점 전에 Frenet 경로를 선택하지 않은 경우다. 간격은 원형 모형 기준이며 실차 안전거리로 환산할 수 없다.",
        size=11,
    )
    fig.savefig("paired.png", dpi=160)
    plt.close(fig)


def examples(observations):
    kinds = ["early", "rejected", "later"]
    selected = [
        next((d for d in observations if d["classification"] == kind), None)
        for kind in kinds
    ]
    colors = ["#375aa4", "#bb522d", "#007d70"]
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.7))
    fig.subplots_adjust(left=0.046, right=0.982, top=0.795, bottom=0.23, wspace=0.19)
    fig.text(
        0.045,
        0.886,
        "돌발 가방    /    처음 경로를 다시 계산할 때 무엇이 보였나?",
        size=19,
        weight="bold",
    )
    for ax, d, heading in zip(
        axes,
        selected,
        [
            "최근접 전 경로 교체",
            "첫 계산에서 감지 · 교체 보류",
            "이후 계산에서 감지 · 교체 보류",
        ],
    ):
        if not d:
            ax.axis("off")
            continue
        k = d["seed"]
        ax.set_title(f"{k}   {heading}", size=12, weight="bold", loc="left")
        for a, c in zip(ARMS, colors):
            r = json.loads(Path(f"S8-{a}-{k}.json").read_text())
            ax.plot(*zip(*(p[1:] for p in r["samples"])), lw=2, color=c)
        ax.add_patch(Circle(r["obj"][:2], 0.2, color="#112844"))
        for t, marker in [(d["detected"], "o"), (d["selection"], "*")]:
            if t is not None:
                p = min(r["samples"], key=lambda x: abs(x[0] - t))
                ax.scatter(
                    p[1],
                    p[2],
                    marker=marker,
                    s=140 if marker == "*" else 56,
                    facecolor="#ffe07e" if marker == "*" else "white",
                    edgecolor="#112844",
                    zorder=6,
                )
        ax.set(
            xlim=(-0.15, 4.2),
            ylim=(-1.33, 1.33),
            xticks=range(5),
            yticks=[-1, 0, 1],
            aspect="equal",
        )
        ax.grid(alpha=0.18)
    fig.legend(
        [Line2D([0], [0], lw=3, color=c) for c in colors],
        ["MPPI", "RPP", "RPP + Frenet"],
        loc="lower center",
        bbox_to_anchor=(0.5, 0.092),
        ncol=3,
        frameon=False,
    )
    fig.text(
        0.045,
        0.045,
        "단위 m  ·  선은 로봇 중심 궤적, 진한 원은 가방, 흰 점은 첫 감지, 별은 경로 선택이다. 각 유형에서 시드가 가장 작은 사례를 표시했다.",
        size=11,
    )
    fig.savefig("examples.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    rows = [audit(f) for f in sorted(Path(".").glob("S?-*.json"))]
    obs = [timeline(r) for r in rows if r["scene"] == 8 and r["arm"] == "FOT"]
    write("timing.csv", obs)
    plot(rows)
    examples(obs)
