import os
import sys
import re
import numpy as np
import plotly.graph_objects as go
import plotly.io as pio

def main():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    header_path = os.path.abspath(os.path.join(base_dir, '..', '..', 'include', 'estimation', 'mcl_voxel_map.h'))
    
    if not os.path.exists(header_path):
        print(f"File not found: {header_path}")
        print("Please run voxel_generator.py first.")
        sys.exit(1)
        
    print(f"Parsing {header_path}...")
    
    with open(header_path, 'r') as f:
        content = f.read()

    # Extract dimensions using regex
    dim_x = int(re.search(r'MCL_MAP_DIM_X\s*=\s*(\d+);', content).group(1))
    dim_y = int(re.search(r'MCL_MAP_DIM_Y\s*=\s*(\d+);', content).group(1))
    dim_z = int(re.search(r'MCL_MAP_DIM_Z\s*=\s*(\d+);', content).group(1))
    
    # Extract the array block
    start_idx = content.find('{')
    end_idx = content.find('}')
    array_content = content[start_idx+1 : end_idx]
    # Clean up commas and whitespace
    raw_vals = [int(v.strip()) for v in array_content.replace('\n', '').split(',') if v.strip()]
    
    # Reconstruct the 3D grid (Z, Y, X) layout
    grid = np.array(raw_vals, dtype=np.uint8).reshape((dim_z, dim_y, dim_x))
    
    # Filter for 'influence cloud' (likelihood <= 50)
    z_idx, y_idx, x_idx = np.where(grid <= 50)
    values = grid[grid <= 50]
    
    # Apply centered offset [-72, 72]
    x_world = x_idx - 72
    y_world = y_idx - 72
    z_world = z_idx
    
    # Create the 3D Scatter 
    scatter = go.Scatter3d(
        x=x_world,
        y=y_world,
        z=z_world,
        mode='markers',
        marker=dict(
            size=2,
            color=values,
            colorscale='Turbo',
            opacity=0.5,
            colorbar=dict(title="Likelihood (0=Wall)", thickness=15)
        ),
        name="Likelihood Field"
    )

    fx, fy = np.meshgrid(np.linspace(-72, 72, 2), np.linspace(-72, 72, 2))
    fz = np.zeros_like(fx)
    floor = go.Surface(
        x=fx, y=fy, z=fz,
        colorscale=[[0, 'rgba(100,100,100,0.2)'], [1, 'rgba(100,100,100,0.2)']],
        showscale=False,
        name="Field Floor"
    )

    fig = go.Figure(data=[scatter, floor])

    fig.update_layout(
        template="plotly_dark",
        scene=dict(
            xaxis=dict(title='X (Right)', range=[-75, 75]),
            yaxis=dict(title='Y (Forward)', range=[-75, 75]),
            zaxis=dict(title='Z (Height)', range=[0, 40]),
            aspectmode='data'
        ),
        margin=dict(l=0, r=0, b=0, t=30),
        title=dict(text="Particle filter field map", x=0.5)
    )

    html_path = os.path.join(base_dir, 'diagnostic_view.html')
    pio.write_html(fig, file=html_path, include_plotlyjs='cdn', auto_open=True)
    print(f"Saved {html_path}")

if __name__ == "__main__":
    main()
