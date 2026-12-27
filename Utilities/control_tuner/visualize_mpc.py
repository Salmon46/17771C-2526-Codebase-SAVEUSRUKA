import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
import sys
import os

def parse_data(file_path):
    data = []
    with open(file_path, 'r') as f:
        for line in f:
            if line.startswith("MPC_DATA:"):
                # MPC_DATA: time, a_x, a_y, a_th, t_x, t_y, t_th, cmd_v, cmd_w, ref_v, ref_w
                parts = line.split("MPC_DATA:")[1].strip().split(",")
                data.append([float(p) for p in parts])
    
    columns = [
        'time', 'a_x', 'a_y', 'a_th', 
        't_x', 't_y', 't_th', 
        'cmd_v', 'cmd_w', 'ref_v', 'ref_w'
    ]
    return pd.DataFrame(data, columns=columns)

def summarize(df):
    position = np.hypot(df['a_x'] - df['t_x'], df['a_y'] - df['t_y'])
    heading = np.degrees((df['a_th'] - df['t_th'] + np.pi) % (2 * np.pi) - np.pi).abs()
    return [
        f"position error: mean {position.mean():.2f} in, max {position.max():.2f} in",
        f"heading error: mean {heading.mean():.1f} deg, max {heading.max():.1f} deg",
    ]


def visualize(df):
    plt.style.use('dark_background')
    fig = plt.figure(figsize=(15, 10), constrained_layout=True)
    fig.canvas.manager.set_window_title('SAVEUSRUKA MPC Tuner')
    
    gs = GridSpec(2, 2, figure=fig)
    
    # 1. XY Path
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(df['t_x'], df['t_y'], 'w--', alpha=0.6, label='Target Path')
    ax1.plot(df['a_x'], df['a_y'], color='#00f2ff', linewidth=2, label='Actual Path')
    ax1.set_title("XY Path Tracking", color='#00f2ff', fontweight='bold')
    ax1.set_xlabel("X (inches)")
    ax1.set_ylabel("Y (inches)")
    ax1.grid(True, alpha=0.2)
    ax1.legend()

    # 2. Heading
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(df['time'], df['t_th'] * (180/np.pi), 'w--', alpha=0.6, label='Target Theta')
    ax2.plot(df['time'], df['a_th'] * (180/np.pi), color='#fbff00', linewidth=2, label='Actual Theta')
    ax2.set_title("Heading Tracking", color='#fbff00', fontweight='bold')
    ax2.set_ylabel("Theta (deg)")
    ax2.grid(True, alpha=0.2)
    ax2.legend()

    # 3. Linear Velocity Effort
    ax3 = fig.add_subplot(gs[1, 0])
    ax3.plot(df['time'], df['ref_v'], 'w--', alpha=0.6, label='Reference V')
    ax3.plot(df['time'], df['cmd_v'], color='#ff3131', label='Commanded V')
    ax3.set_title("Linear Velocity (V)", color='#ff3131', fontweight='bold')
    ax3.grid(True, alpha=0.2)
    ax3.legend(loc='upper right', fontsize='small')

    # 4. Angular Velocity Effort
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.plot(df['time'], df['ref_w'], 'w--', alpha=0.6, label='Reference Omega')
    ax4.plot(df['time'], df['cmd_w'], color='#39ff14', label='Commanded Omega')
    ax4.set_title("Angular Velocity (Omega)", color='#39ff14', fontweight='bold')
    ax4.grid(True, alpha=0.2)
    ax4.legend(loc='upper right', fontsize='small')

    plt.show()

if __name__ == "__main__":
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mpc_mock_data.txt')
    df = parse_data(path)
    if df.empty:
        sys.exit(f"No 'MPC_DATA:' lines in {path}")
    print(f"{len(df)} samples")
    print("\n".join(summarize(df)))
    visualize(df)
