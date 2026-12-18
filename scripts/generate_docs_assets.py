"""Generate verified benchmark plots and HUD/minimap snapshots for documentation."""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from src.main import run_simulation_benchmark  # noqa: E402


def main() -> None:
    out_dir = Path(__file__).resolve().parent.parent / "docs" / "images"
    out_dir.mkdir(parents=True, exist_ok=True)

    tracks = ["oval", "circuit", "hairpin", "dashed"]
    summary = []
    cte_series = {}

    for track in tracks:
        metrics = run_simulation_benchmark(
            track=track,
            steps=750,
            headless=True,
            output_dir=out_dir,
        )
        summary.append(metrics)
        with open(out_dir / f"{track}_metrics.json", "r", encoding="utf-8") as f:
            cte_series[track] = json.load(f)["cte_history"]

    # Plot Cross-Track Error comparison across all 4 tracks
    fig, ax = plt.subplots(figsize=(10, 4.4), dpi=150)
    colors = {
        "oval": "#22c55e",
        "circuit": "#38bdf8",
        "hairpin": "#f59e0b",
        "dashed": "#a855f7",
    }
    for track in tracks:
        ax.plot(
            cte_series[track],
            label=f"{track.title()} (RMS={next(s['rms_cte_px'] for s in summary if s['track']==track)} px)",
            color=colors[track],
            linewidth=1.5,
        )
    ax.set_title("Closed-Loop Cross-Track Error (CTE) Across 4 Simulated Tracks")
    ax.set_xlabel("Simulation Frame (Step)")
    ax.set_ylabel("Cross-Track Error (px)")
    ax.grid(True, alpha=0.25)
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(out_dir / "benchmark_cte.png")
    plt.close(fig)

    with open(out_dir / "benchmark_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
