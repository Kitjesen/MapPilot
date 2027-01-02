"""Draw the current LingTu TopoNav3D + 3D local navigation pipeline for README."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

plt.rcParams.update({
    "font.family": "Arial",
    "font.size": 10,
    "svg.fonttype": "none",
    "savefig.facecolor": "white",
})
fig, ax = plt.subplots(figsize=(9.2, 2.6))
fig.subplots_adjust(left=0, right=1, top=1, bottom=0)
ax.set(xlim=(0, 1), ylim=(0, 1))
ax.axis("off")

nodes = [
    (0.014, "SaveMap + DUFOMap", "LTLIO / PGO audit\nGhost & dynamic clean"),
    (0.264, "3D Surface Graph (.nav/)", "Multi-level support\nStair & slope edges"),
    (0.514, "TopoNav3D Global", "lingtu_toponav A*\nNo-go & bounds policy"),
    (0.764, "ScanGrid + ESDF + MPPI", "Live 3D collision\nPitched final safety"),
]
width, bottom, height = 0.222, 0.48, 0.45
for x, title, detail in nodes:
    ax.add_patch(
        FancyBboxPatch(
            (x, bottom),
            width,
            height,
            boxstyle="round,pad=0.008,rounding_size=0.02",
            linewidth=0.9,
            edgecolor="#9db3b8",
            facecolor="#f4f8f8",
        )
    )
    ax.text(x + width / 2, 0.80, title, ha="center", va="center", weight="bold", color="#14292f")
    ax.text(x + width / 2, 0.62, detail, ha="center", va="center", linespacing=1.48, color="#3d545c")

for i in range(3):
    ax.add_patch(
        FancyArrowPatch(
            (nodes[i][0] + width + 0.008, 0.705),
            (nodes[i + 1][0] - 0.010, 0.705),
            arrowstyle="-|>",
            mutation_scale=10,
            linewidth=1.1,
            color="#087f73",
        )
    )

ax.add_patch(
    FancyBboxPatch(
        (0.27, 0.07),
        0.70,
        0.21,
        boxstyle="round,pad=0.008,rounding_size=0.02",
        linewidth=0.9,
        edgecolor="#9db3b8",
        facecolor="white",
    )
)
ax.text(
    0.62,
    0.175,
    "Goal / Mode API  +  robot body envelope, support, clearance & glass.json barriers",
    ha="center",
    va="center",
    color="#3d545c",
)
ax.add_patch(
    FancyArrowPatch(
        (0.625, 0.29),
        (0.625, 0.47),
        arrowstyle="-|>",
        mutation_scale=10,
        linewidth=1.1,
        color="#087f73",
    )
)
out = Path(__file__).resolve().parent
fig.savefig(out / "pipeline.svg")
fig.savefig(out / "pipeline.png", dpi=180)
plt.close(fig)
