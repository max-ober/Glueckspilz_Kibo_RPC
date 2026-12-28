import glob
import os
import pandas as pd
import matplotlib.pyplot as plt

files = sorted(glob.glob("~/Desktop/krpc/krpc7th-simulator/users/motion_logs/*.csv"))

for filepath in files:
    df = pd.read_csv(filepath)
    df["t"] = df["stamp"] - df["stamp"].iloc[0]
    name = os.path.splitext(os.path.basename(filepath))[0]

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    fig.suptitle(name)

    df.plot(x="t", y=["vx", "vy", "vz"], ax=axes[0], title="Linear Velocity (m/s)")
    axes[0].set_ylabel("m/s")
    axes[0].grid(True)

    df.plot(x="t", y=["wx", "wy", "wz"], ax=axes[1], title="Angular Velocity (rad/s)")
    axes[1].set_ylabel("rad/s")
    axes[1].grid(True)

    df.plot(x="t", y=["ax", "ay", "az"], ax=axes[2], title="Linear Acceleration (m/s²)")
    axes[2].set_ylabel("m/s²")
    axes[2].set_xlabel("Time (s)")
    axes[2].grid(True)

    plt.tight_layout()
    plt.savefig(f"./visualize/plots/{name}.png", dpi=150)

plt.show()
