import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
import sys
import os

def parse_data(file_path):
    data = []
    with open(file_path, 'r') as f:
        for line in f:
            if line.startswith("DATA:"):
                # DATA: time, x, y, th, l_target, l_act, l_z1, l_z2, l_u, r_target, r_act, r_z1, r_z2, r_u
                parts = line.split("DATA:")[1].strip().split(",")
                data.append([float(p) for p in parts])
    
    columns = [
        'time', 'x', 'y', 'theta', 
        'l_target', 'l_act', 'l_z1', 'l_z2', 'l_u', 
        'r_target', 'r_act', 'r_z1', 'r_z2', 'r_u'
    ]
    return pd.DataFrame(data, columns=columns)

def summarize(df):
    """Averages worth a look, with the constant in tunables.hpp each one points to."""
    lines = []
    for side in ('l', 'r'):
        error = (df[f'{side}_target'] - df[f'{side}_act']).abs().mean()
        estimate = (df[f'{side}_act'] - df[f'{side}_z1']).abs().mean()
        disturbance = df[f'{side}_z2'].abs().max()
        lines.append(f"{side}: tracking error {error:.1f} in/s (adrc_w_c), "
                     f"observer error {estimate:.1f} in/s (adrc_w_o), "
                     f"largest disturbance {disturbance:.1f} (adrc_b0)")
    return lines


def visualize(df):
    plt.style.use('dark_background')
    fig = plt.figure(figsize=(15, 10), constrained_layout=True)
    fig.canvas.manager.set_window_title('SAVEUSRUKA Control Loop Tuner')
    
    gs = GridSpec(3, 2, figure=fig)
    
    # 1. XY Path
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(df['x'], df['y'], color='#00f2ff', linewidth=2, label='Actual Path')
    ax1.set_title("XY Path (Top Down)", color='#00f2ff', fontweight='bold')
    ax1.set_xlabel("X (inches)")
    ax1.set_ylabel("Y (inches)")
    ax1.grid(True, alpha=0.2)
    ax1.legend()

    # 2. Linear Velocity
    ax2 = fig.add_subplot(gs[0, 1])
    avg_target = (df['l_target'] + df['r_target']) / 2
    avg_act = (df['l_act'] + df['r_act']) / 2
    ax2.plot(df['time'], avg_target, 'w--', alpha=0.5, label='Target V')
    ax2.plot(df['time'], avg_act, color='#fbff00', linewidth=2, label='Actual V')
    ax2.set_title("Chassis Velocity Tracking", color='#fbff00', fontweight='bold')
    ax2.set_ylabel("Inches/sec")
    ax2.grid(True, alpha=0.2)
    ax2.legend()

    # 3. Left ADRC
    ax3 = fig.add_subplot(gs[1, 0])
    ax3.plot(df['time'], df['l_target'], 'w--', alpha=0.5, label='L Target')
    ax3.plot(df['time'], df['l_act'], color='#ff3131', label='L Actual')
    ax3.plot(df['time'], df['l_z1'], ':', color='#ff9100', label='L ESO Est')
    ax3.set_title("Left side", color='#ff3131', fontweight='bold')
    ax3.grid(True, alpha=0.2)
    ax3.legend(loc='upper right', fontsize='small')

    # 4. Right ADRC
    ax4 = fig.add_subplot(gs[1, 1])
    ax4.plot(df['time'], df['r_target'], 'w--', alpha=0.5, label='R Target')
    ax4.plot(df['time'], df['r_act'], color='#39ff14', label='R Actual')
    ax4.plot(df['time'], df['r_z1'], ':', color='#00ff41', label='R ESO Est')
    ax4.set_title("Right side", color='#39ff14', fontweight='bold')
    ax4.grid(True, alpha=0.2)
    ax4.legend(loc='upper right', fontsize='small')

    # 5. Disturbance z2 (Left)
    ax5 = fig.add_subplot(gs[2, 0])
    ax5.plot(df['time'], df['l_z2'], color='#bd00ff', label='L Dist (z2)')
    # Secondary axis for voltage
    ax5_v = ax5.twinx()
    ax5_v.fill_between(df['time'], df['l_u']/1000.0, color='#ff00ff', alpha=0.1, label='L Volts')
    ax5_v.set_ylabel("Voltage (V)", color='#ff00ff')
    ax5.set_title("Left Disturbance vs Output", color='#bd00ff', fontweight='bold')
    ax5.set_xlabel("Time (ms)")
    ax5.grid(True, alpha=0.1)

    # 6. Disturbance z2 (Right)
    ax6 = fig.add_subplot(gs[2, 1])
    ax6.plot(df['time'], df['r_z2'], color='#0066ff', label='R Dist (z2)')
    ax6_v = ax6.twinx()
    ax6_v.fill_between(df['time'], df['r_u']/1000.0, color='#00ccff', alpha=0.1, label='R Volts')
    ax6_v.set_ylabel("Voltage (V)", color='#00ccff')
    ax6.set_title("Right Disturbance vs Output", color='#0066ff', fontweight='bold')
    ax6.set_xlabel("Time (ms)")
    ax6.grid(True, alpha=0.1)

    plt.show()

if __name__ == "__main__":
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mock_data.txt')
    df = parse_data(path)
    if df.empty:
        sys.exit(f"No 'DATA:' lines in {path}")
    print(f"{len(df)} samples")
    print("\n".join(summarize(df)))
    visualize(df)
