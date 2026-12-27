import plotly.graph_objects as go
import numpy as np

# Robot size in inches
length = 17.8  # Y axis (Forward/Back)
width = 17.5   # X axis (Left/Right)
height = 18.0  # Z axis (Up/Down)

# The sensor configuration from localization.cpp
sensors = [
    {"name": "Front", "pos": [0.75, 5.4, 11.3], "yaw": 0.0, "pitch": 0.0, "color": "cyan"},
    {"name": "Right", "pos": [5.95, -3.15, 8.0], "yaw": 90.0, "pitch": 0.0, "color": "lime"},
    {"name": "Left", "pos": [-6.75, -3.15, 8.0], "yaw": -90.0, "pitch": 0.0, "color": "orange"},
    {"name": "Back", "pos": [-0.75, -3.25, 7.25], "yaw": 180.0, "pitch": 0.0, "color": "magenta"}
]

# Create wireframe for the robot Hull
# X bounds: -width/2 to +width/2
# Y bounds: -length/2 to +length/2
# Z bounds: 0 to height
x_bounds = [-width/2, width/2]
y_bounds = [-length/2, length/2]
z_bounds = [0, height]

lines_x = []
lines_y = []
lines_z = []

# Bot Extents
hull_corners = [
    [x_bounds[0], y_bounds[0], 0], [x_bounds[1], y_bounds[0], 0],
    [x_bounds[1], y_bounds[1], 0], [x_bounds[0], y_bounds[1], 0],
    [x_bounds[0], y_bounds[0], 0], # Back to start (bottom square)
    
    [x_bounds[0], y_bounds[0], height], # Go up
    [x_bounds[1], y_bounds[0], height], [x_bounds[1], y_bounds[1], height],
    [x_bounds[0], y_bounds[1], height], [x_bounds[0], y_bounds[0], height], # top square
]

# Extract coords
hx = [c[0] for c in hull_corners]
hy = [c[1] for c in hull_corners]
hz = [c[2] for c in hull_corners]

# Add vertical pillars missing from continuous loop
pillars_x = [x_bounds[1], x_bounds[1], None, x_bounds[1], x_bounds[1], None, x_bounds[0], x_bounds[0]]
pillars_y = [y_bounds[0], y_bounds[0], None, y_bounds[1], y_bounds[1], None, y_bounds[1], y_bounds[1]]
pillars_z = [0, height, None, 0, height, None, 0, height]

layout_traces = []

layout_traces.append(go.Scatter3d(
    x=hx + [None] + pillars_x,
    y=hy + [None] + pillars_y,
    z=hz + [None] + pillars_z,
    mode='lines',
    line=dict(color='rgba(255, 255, 255, 0.2)', width=4),
    name='Robot Hull'
))

# Tracking Center point
layout_traces.append(go.Scatter3d(
    x=[0], y=[0], z=[0],
    mode='markers+text',
    marker=dict(size=6, color='red'),
    text=["Tracking Center (0,0,0)"],
    textposition="bottom center",
    name="Tracking Center"
))

# Add sensors and their FOV ray directions
for s in sensors:
    sx, sy, sz = s["pos"]
    yaw_rad = np.radians(s["yaw"])
    pitch_rad = np.radians(s["pitch"])
    
    # Ray direction
    ray_len = 5.0
    dx = np.sin(yaw_rad) * np.cos(pitch_rad) * ray_len
    dy = np.cos(yaw_rad) * np.cos(pitch_rad) * ray_len
    dz = np.sin(pitch_rad) * ray_len
    
    layout_traces.append(go.Scatter3d(
        x=[sx], y=[sy], z=[sz],
        mode='markers+text',
        marker=dict(size=8, color=s["color"]),
        text=[s["name"]],
        textposition="top center",
        name=f"Sensor: {s['name']}"
    ))
    
    # Ray line
    layout_traces.append(go.Scatter3d(
         x=[sx, sx+dx], y=[sy, sy+dy], z=[sz, sz+dz],
         mode='lines',
         line=dict(color=s["color"], width=3, dash='dash'),
         showlegend=False
    ))

fig = go.Figure(data=layout_traces)

# Setup Environment
fig.update_layout(
    title='Robot Sensor Configuration',
    template='plotly_dark',
    scene=dict(
        xaxis=dict(title='X (Left/Right) inches', range=[-12, 12]),
        yaxis=dict(title='Y (Forward/Back) inches', range=[-12, 12]),
        zaxis=dict(title='Z (Height) inches', range=[0, 20]),
        aspectmode='cube'
    ),
    margin=dict(l=0, r=0, b=0, t=40)
)

fig.show()
