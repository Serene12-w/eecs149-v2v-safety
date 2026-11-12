"""Matplotlib replay and export; simulation does not depend on GUI timing."""
from math import cos, sin
from .geometry import RADAR_POSE


def visualize(history: list[dict], output: str | None = None):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    fig, ax = plt.subplots(figsize=(9, 6))

    def draw(index):
        ax.clear()
        row, radar = history[index], RADAR_POSE
        robot = row["robot"]
        ax.plot([r["robot"]["x"] for r in history[:index+1]],
                [r["robot"]["y"] for r in history[:index+1]], "b-", label="Robot path")
        ax.plot([0, 14], [0, 0], "k:", alpha=0.3, label="Planned path")
        ax.scatter([radar.x], [radar.y], marker="^", color="purple", label="Radar A")
        ax.arrow(radar.x, radar.y, cos(radar.theta), sin(radar.theta), width=.03, color="purple")
        ax.scatter([robot["x"]], [robot["y"]], color="blue", label="Robot B")
        ax.arrow(robot["x"], robot["y"], cos(robot["heading"]), sin(robot["heading"]), width=.03, color="blue")
        for obs in row["observations"]:
            age = row["timestamp"]-obs["timestamp"]
            ax.scatter([obs["x"]+obs["vx"]*age], [obs["y"]+obs["vy"]*age], color="red", label="Pedestrian (age aligned)")
        for path in row["predictions"]:
            ax.plot([p["x"] for p in path], [p["y"] for p in path], "r--", label="Pedestrian prediction")
        ax.set(xlim=(-2, 14), ylim=(-6, 18), xlabel="World x (m)", ylabel="World y (m)",
               title=f't={row["timestamp"]:.1f}s | risk={row["risk"]} | FSM={robot["fsm_state"]} | speed={robot["speed"]:.2f} m/s')
        ax.set_aspect("equal")
        ax.grid(True)
        ax.legend(loc="upper right", fontsize=8)
        fig.tight_layout()

    if output:
        # Capture an informative risk event, with the path accumulated to that time.
        index = next((i for i, row in enumerate(history) if row["risk"] == "HIGH" and row["data_valid"]), len(history)-1)
        draw(index)
        fig.savefig(output, dpi=140)
        plt.close(fig)
    else:
        animation = FuncAnimation(fig, draw, frames=len(history), interval=100, repeat=False)
        plt.show()
        return animation
