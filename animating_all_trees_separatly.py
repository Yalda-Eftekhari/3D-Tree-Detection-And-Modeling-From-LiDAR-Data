import open3d as o3d
import numpy as np
import imageio
import os
import gc

# === Config ===
PLY_DIR         = "point_clouds/alpha_shape"
OUTPUT_ROOT     = "turntable_outputs"
image_width     = 1024
image_height    = 1024
azimuth_frames  = 60
elevation_frames= 60
orbit_radius_scale = 1.5
elevation_ratio = 0.1
fps             = 15

os.makedirs(OUTPUT_ROOT, exist_ok=True)

def make_turntable(ply_path, tree_name):
    # Prepare output paths
    frames_dir = os.path.join(OUTPUT_ROOT, tree_name, "frames")
    gif_path   = os.path.join(OUTPUT_ROOT, f"{tree_name}.gif")
    os.makedirs(frames_dir, exist_ok=True)
    print(f"Generating turntable for {tree_name}")

    # Load point cloud
    pcd = o3d.io.read_point_cloud(ply_path)
    if len(pcd.points) == 0:
        print(f"{tree_name} empty, skipping")
        return

    # Compute camera parameters
    center        = pcd.get_center()
    bbox          = pcd.get_axis_aligned_bounding_box()
    diag          = np.linalg.norm(bbox.get_extent())
    radius        = diag * orbit_radius_scale
    base_elevation= diag * elevation_ratio

    images = []
    frame_id = 0

    # Create a fresh Visualizer
    vis = o3d.visualization.Visualizer()
    vis.create_window(visible=False, width=image_width, height=image_height)
    view_ctl = vis.get_view_control()
    view_ctl.set_zoom(0.7)

    # ===== AZIMUTH SWEEP =====
    vis.clear_geometries()
    vis.add_geometry(pcd)
    for i in range(azimuth_frames):
        theta = 2 * np.pi * i / azimuth_frames
        eye   = center + radius * np.array([np.cos(theta), np.sin(theta), base_elevation])
        up    = np.array([0,0,1])
        front = (center - eye) / np.linalg.norm(center - eye)

        view_ctl.set_lookat(center)
        view_ctl.set_up(up)
        view_ctl.set_front(front)

        vis.poll_events()
        vis.update_renderer()
        fn = os.path.join(frames_dir, f"frame_{frame_id:03d}.png")
        vis.capture_screen_image(fn)
        images.append(imageio.imread(fn))
        frame_id += 1

    # ===== ELEVATION ROCK =====
    vis.clear_geometries()
    vis.add_geometry(pcd)
    for i in range(elevation_frames):
        tilt = np.pi/3 * np.sin(2 * np.pi * i / elevation_frames)
        eye  = center + radius * np.array([1,0,np.sin(tilt)])
        up   = np.array([0,0,1])
        front= (center - eye) / np.linalg.norm(center - eye)

        view_ctl.set_lookat(center)
        view_ctl.set_up(up)
        view_ctl.set_front(front)

        vis.poll_events()
        vis.update_renderer()
        fn = os.path.join(frames_dir, f"frame_{frame_id:03d}.png")
        vis.capture_screen_image(fn)
        images.append(imageio.imread(fn))
        frame_id += 1

    # Tear down
    vis.destroy_window()
    del vis
    gc.collect()

    # Assemble GIF
    imageio.mimsave(gif_path, images, fps=fps)
    print(f"Saved GIF: {gif_path} ({frame_id} frames)")

# Main loop
for ply_file in sorted(os.listdir(PLY_DIR)):
    if not ply_file.lower().endswith(".ply"):
        continue
    tree_name = os.path.splitext(ply_file)[0]
    ply_path  = os.path.join(PLY_DIR, ply_file)
    make_turntable(ply_path, tree_name)

print("All turntables generated.")
