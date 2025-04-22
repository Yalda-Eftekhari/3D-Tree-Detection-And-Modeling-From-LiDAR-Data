import open3d as o3d
import numpy as np
import imageio
import os

# === Config ===
input_file = "classified_clusters/tree_0.ply"
output_folder = "turntable_frames"
output_gif = "turntable_double_rotation.gif"
image_width = 1024
image_height = 1024
azimuth_frames = 60
elevation_frames = 60
orbit_radius_scale = 1.5
elevation_ratio = 0.1

# === Load point cloud ===
pcd = o3d.io.read_point_cloud(input_file)
if len(pcd.points) == 0:
    raise ValueError("❌ Loaded point cloud is empty!")

center = pcd.get_center()
bbox = pcd.get_axis_aligned_bounding_box()
extent = bbox.get_extent()
diagonal = np.linalg.norm(extent)
radius = diagonal * orbit_radius_scale
base_elevation = diagonal * elevation_ratio

# === Setup visualizer ===
os.makedirs(output_folder, exist_ok=True)
vis = o3d.visualization.Visualizer()
vis.create_window(visible=False, width=image_width, height=image_height)
vis.add_geometry(pcd)
view_ctl = vis.get_view_control()
view_ctl.set_zoom(0.7)

frame_id = 0

# === Phase 1: Horizontal rotation (azimuth) ===
for i in range(azimuth_frames):
    angle = 2 * np.pi * i / azimuth_frames
    eye = center + radius * np.array([np.cos(angle), np.sin(angle), base_elevation])
    up = np.array([0, 0, 1])
    front = (center - eye) / np.linalg.norm(center - eye)

    view_ctl.set_lookat(center)
    view_ctl.set_up(up)
    view_ctl.set_front(front)

    vis.poll_events()
    vis.update_renderer()
    vis.capture_screen_image(os.path.join(output_folder, f"frame_{frame_id:03d}.png"))
    frame_id += 1

# === Phase 2: Vertical tilt (elevation) ===
for i in range(elevation_frames):
    tilt = np.pi / 3 * np.sin(2 * np.pi * i / elevation_frames)  # Up and down rocking
    # camera stays on X axis orbit
    eye = center + radius * np.array([1, 0, np.sin(tilt)])
    up = np.array([0, 0, 1])
    front = (center - eye) / np.linalg.norm(center - eye)

    view_ctl.set_lookat(center)
    view_ctl.set_up(up)
    view_ctl.set_front(front)

    vis.poll_events()
    vis.update_renderer()
    vis.capture_screen_image(os.path.join(output_folder, f"frame_{frame_id:03d}.png"))
    frame_id += 1

vis.destroy_window()
print("Frames for both rotations saved.")

# === Make GIF ===
images = []
for i in range(frame_id):
    path = os.path.join(output_folder, f"frame_{i:03d}.png")
    images.append(imageio.imread(path))
imageio.mimsave(output_gif, images, fps=15)
print(f"Double-axis rotation saved as: {output_gif}")
