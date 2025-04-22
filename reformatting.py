from plyfile import PlyData
import numpy as np
import open3d as o3d

# === Input / Output files ===
input_file = "point_clouds/dijon_9.ply"
output_file = "point_clouds/dijon_9_reformatted.ply"

# === Load the binary .ply file ===
print("Reading:", input_file)
plydata = PlyData.read(input_file)

# === Detect field names (case-insensitive match for x/y/z) ===
vertex = plydata['vertex']
field_names = vertex.data.dtype.names

def get_field(name):
    for f in field_names:
        if f.lower() == name:
            return f
    raise ValueError(f"Field '{name}' not found in PLY file. Available fields: {field_names}")

x_field = get_field("x")
y_field = get_field("y")
z_field = get_field("z")

# === Extract and convert to float32 ===
X = np.array(vertex.data[x_field], dtype=np.float32)
Y = np.array(vertex.data[y_field], dtype=np.float32)
Z = np.array(vertex.data[z_field], dtype=np.float32)

points = np.vstack((X, Y, Z)).T

# === Create Open3D point cloud ===
pcd = o3d.geometry.PointCloud()
pcd.points = o3d.utility.Vector3dVector(points)

# === Save as clean Open3D-compatible ASCII .ply ===
o3d.io.write_point_cloud(output_file, pcd, write_ascii=True)
print(f"Converted and saved to: {output_file}")
