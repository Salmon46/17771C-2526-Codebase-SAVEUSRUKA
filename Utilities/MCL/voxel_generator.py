import os
import sys
import numpy as np
try:
    import trimesh
except ImportError:
    print("Please install trimesh: pip install trimesh numpy scipy")
    sys.exit(1)
from scipy.ndimage import distance_transform_edt

def main():
    base_dir = os.path.dirname(os.path.abspath(__file__))
    if len(sys.argv) < 2:
        glb_path = os.path.join(base_dir, '..', 'Traj-to-sequence', 'Field-NO-BALLS.glb')
    else:
        glb_path = sys.argv[1]
        
    print(f"Loading {glb_path}...")
    try:
        scene = trimesh.load(glb_path, force='mesh')
        mesh = scene
    except Exception as e:
        print(f"Failed to load: {e}")
        sys.exit(1)

    # 1. Scale and Center mesh
    # Only center X and Y. Shift Z so the absolute lowest point is at exactly Z=0
    cx, cy, cz = mesh.centroid
    min_z = mesh.bounds[0][2]
    mesh.apply_translation([-cx, -cy, -min_z])
    
    # Scale to 144 inches width/length
    bounds = mesh.bounds
    max_dim = max(bounds[1][0] - bounds[0][0], bounds[1][1] - bounds[0][1])
    scale = 144.0 / max_dim
    mesh.apply_scale(scale)
    
    # Shift globally so mesh center (0,0) is at indices (72, 72)
    # This allows LemLib's (-72, 72) world space to map into our (0, 145) indices.
    mesh.apply_translation([72, 72, 0])
    print("Mesh scaled and centered. Field origin at index (72, 72).")

    # 2. Voxelize
    DIM = 145 
    HEIGHT = 36 
    grid = np.zeros((DIM, DIM, HEIGHT), dtype=bool)

    print("Voxelizing surfaces using multi-axis raycasting...")
    
    def add_intersections(origins, directions):
        locs, ray_idx, tri_idx = mesh.ray.intersects_location(origins, directions, multiple_hits=True)
        for loc in locs:
            ix, iy, iz = np.round(loc).astype(int)
            if 0 <= ix < DIM and 0 <= iy < DIM and 0 < iz < HEIGHT: # Skip Z=0 floor hits
                grid[ix, iy, iz] = True

    # Build sampling grids
    # Z-axis (Tops/Bottoms)
    x_i, y_i = np.meshgrid(np.arange(DIM), np.arange(DIM))
    flat_x, flat_y = x_i.flatten(), y_i.flatten()
    add_intersections(np.stack([flat_x, flat_y, np.full(DIM*DIM, 100.0)], axis=1), np.tile([0,0,-1], (DIM*DIM,1)))
    add_intersections(np.stack([flat_x, flat_y, np.full(DIM*DIM, -5.0)], axis=1), np.tile([0,0,1], (DIM*DIM,1)))

    # X-axis (Sides)
    y_s, z_s = np.meshgrid(np.arange(DIM), np.arange(HEIGHT))
    flat_y2, flat_z = y_s.flatten(), z_s.flatten()
    add_intersections(np.stack([np.full(DIM*HEIGHT, -5.0), flat_y2, flat_z], axis=1), np.tile([1,0,0], (DIM*HEIGHT,1)))
    add_intersections(np.stack([np.full(DIM*HEIGHT, 150.0), flat_y2, flat_z], axis=1), np.tile([-1,0,0], (DIM*HEIGHT,1)))

    # Y-axis (Sides)
    x_s, z_s2 = np.meshgrid(np.arange(DIM), np.arange(HEIGHT))
    flat_x2, flat_z2 = x_s.flatten(), z_s2.flatten()
    add_intersections(np.stack([flat_x2, np.full(DIM*HEIGHT, -5.0), flat_z2], axis=1), np.tile([0,1,0], (DIM*HEIGHT,1)))
    add_intersections(np.stack([flat_x2, np.full(DIM*HEIGHT, 150.0), flat_z2], axis=1), np.tile([0,-1,0], (DIM*HEIGHT,1)))

    # 3. Distance Transform
    print("Computing 3D Distance Map...")
    distances = distance_transform_edt(~grid)
    
    # Cap likelihood mapping
    max_dist_inches = 24.0
    likelihood_raw = np.clip((distances / max_dist_inches) * 255.0, 0, 255).astype(np.uint8)
    
    # Memory Layout: (Z, Y, X) for fastest X access in C++
    likelihood = np.transpose(likelihood_raw, (2, 1, 0))

    # 4. Export
    out_path = os.path.abspath(os.path.join(base_dir, '..', '..', 'include', 'estimation', 'mcl_voxel_map.h'))
    print(f"Exporting to {out_path}...")
    with open(out_path, 'w') as f:
        f.write("#pragma once\n#include <cstdint>\n\n")
        f.write(f"constexpr int MCL_MAP_DIM_X = {DIM};\n")
        f.write(f"constexpr int MCL_MAP_DIM_Y = {DIM};\n")
        f.write(f"constexpr int MCL_MAP_DIM_Z = {HEIGHT};\n\n")
        f.write(f"constexpr uint8_t MAP_VOXEL_FIELD[{DIM * DIM * HEIGHT}] = {{\n")
        
        flat = likelihood.flatten()
        for i in range(0, len(flat), 20):
            f.write("    " + ", ".join(map(str, flat[i:i+20])) + ",\n")
        f.write("};\n")
        
    print(f"Success! Output uses {len(flat)/1024:.2f} KB.")

if __name__ == "__main__":
    main()
