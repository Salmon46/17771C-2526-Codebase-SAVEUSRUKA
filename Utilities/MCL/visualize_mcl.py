import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
import sys

def parse_data(file_path):
    data = []
    with open(file_path, 'r') as f:
        for line in f:
            if line.startswith("MCL_DATA:"):
                # MCL_DATA: time, o_x, o_y, o_th, m_x, m_y, m_th
                parts = line.split("MCL_DATA:")[1].strip().split(",")
                data.append([float(p) for p in parts])
    
    columns = ['time', 'o_x', 'o_y', 'o_th', 'm_x', 'm_y', 'm_th']
    return pd.DataFrame(data, columns=columns)

def summarize(df):
    """How far the particle filter is from odometry."""
    distance = np.hypot(df['m_x'] - df['o_x'], df['m_y'] - df['o_y'])
    heading = ((df['m_th'] - df['o_th'] + 180) % 360 - 180).abs()
    return [
        f"distance: max {distance.max():.2f} in, at the end {distance.iloc[-1]:.2f} in",
        f"heading: max {heading.max():.1f} deg",
    ]


def visualize(df):
    plt.style.use('dark_background')
    fig = plt.figure(figsize=(15, 10), constrained_layout=True)
    fig.canvas.manager.set_window_title('SAVEUSRUKA MCL Tuner')
    
    gs = GridSpec(2, 2, figure=fig)
    
    # 1. XY Path (MCL vs Odom)
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(df['o_x'], df['o_y'], '--', color='#ff9100', linewidth=2, label='LemLib Odom')
    ax1.plot(df['m_x'], df['m_y'], color='#00f2ff', linewidth=2, label='MCL Filter')
    ax1.set_title("XY Trajectory (Odom vs MCL)", color='#00f2ff', fontweight='bold')
    ax1.set_xlabel("X (inches)")
    ax1.set_ylabel("Y (inches)")
    ax1.grid(True, alpha=0.2)
    ax1.legend()

    # 2. Distance Drift Over Time
    ax2 = fig.add_subplot(gs[0, 1])
    dist_error = np.hypot(df['m_x'] - df['o_x'], df['m_y'] - df['o_y'])
    ax2.plot(df['time'], dist_error, color='#ff3131', linewidth=2)
    ax2.set_title("Distance between the two", color='#ff3131', fontweight='bold')
    ax2.set_xlabel("Time (ms)")
    ax2.set_ylabel("Error (inches)")
    ax2.grid(True, alpha=0.2)

    # 3. Individual X/Y Decomposition
    ax3 = fig.add_subplot(gs[1, 0])
    ax3.plot(df['time'], df['o_x'], 'w--', alpha=0.5, label='Odom X')
    ax3.plot(df['time'], df['o_y'], 'w--', alpha=0.2, label='Odom Y')
    ax3.plot(df['time'], df['m_x'], color='#39ff14', label='MCL X')
    ax3.plot(df['time'], df['m_y'], color='#bd00ff', label='MCL Y')
    ax3.set_title("X and Y", color='#39ff14', fontweight='bold')
    ax3.set_xlabel("Time (ms)")
    ax3.set_ylabel("Inches")
    ax3.grid(True, alpha=0.2)
    ax3.legend(loc='lower left', fontsize='small')

    # 4. Theta
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.plot(df['time'], df['o_th'], '--', color='#ff9100', label='Odom Th')
    ax4.plot(df['time'], df['m_th'], color='#fbff00', linewidth=2, label='MCL Th')
    ax4.set_title("Heading", color='#fbff00', fontweight='bold')
    ax4.set_xlabel("Time (ms)")
    ax4.set_ylabel("Degrees")
    ax4.grid(True, alpha=0.2)
    ax4.legend()

    plt.show()

if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit('Usage: python visualize_mcl.py <log file>')
    path = sys.argv[1]
    df = parse_data(path)
    if df.empty:
        sys.exit(f"No 'MCL_DATA:' lines in {path}")
    print(f"{len(df)} samples")
    print("\n".join(summarize(df)))
    visualize(df)
