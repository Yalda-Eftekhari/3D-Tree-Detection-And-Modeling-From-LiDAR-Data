import open3d as o3d
import numpy as np
import matplotlib.pyplot as plt
import os

# Input tree file
input_tree = "reclustered_trees/tree_5.ply"
base_name = os.path.splitext(os.path.basename(input_tree))[0]

# Load point cloud
pcd = o3d.io.read_point_cloud(input_tree)
points = np.asarray(pcd.points)
if points.size == 0:
    raise ValueError("Point cloud is empty!")

# Visualize original point cloud
o3d.visualization.draw_geometries([pcd], window_name="Original Point Cloud")

# Estimate normals
pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.5, max_nn=30))
pcd.orient_normals_consistent_tangent_plane(30)

# Build alpha shape
alpha = 1.0
mesh = o3d.geometry.TriangleMesh.create_from_point_cloud_alpha_shape(pcd, alpha)
mesh.compute_vertex_normals()

# Visualize alpha shape mesh
o3d.visualization.draw_geometries([mesh], window_name="Alpha Shape Mesh")

# Prepare output paths
output_mesh = f"point_clouds/alpha_shape/alpha_shape_mesh_{base_name}.ply"
output_cloud = f"point_clouds/alpha_shape/simplified_tree_surface_{base_name}.ply"
os.makedirs(os.path.dirname(output_mesh), exist_ok=True)

# Save the alpha shape mesh
o3d.io.write_triangle_mesh(output_mesh, mesh)

# Simplify mesh to point cloud from mesh vertices
vertices = np.asarray(mesh.vertices)
simplified_cloud = o3d.geometry.PointCloud()
simplified_cloud.points = o3d.utility.Vector3dVector(vertices)

# Color by height
z = vertices[:, 2]
z_norm = (z - z.min()) / (np.ptp(z) + 1e-6)
colors = plt.cm.jet(z_norm)[:, :3]
simplified_cloud.colors = o3d.utility.Vector3dVector(colors)

# Save the simplified point cloud
o3d.io.write_point_cloud(output_cloud, simplified_cloud)

# Visualize simplified tree surface
o3d.visualization.draw_geometries([simplified_cloud], window_name="Simplified Tree Surface")

# ===============================
# PARAMETER EXTRACTION (Rutzinger et al. 2010)
# ===============================

tree_height  = float(z.max() - z.min())
stem_base_z  = float(np.percentile(z, 10))
crown_height = tree_height - (stem_base_z - z.min())

xy = vertices[:, :2]
crown_width = float(max(np.ptp(xy[:, 0]), np.ptp(xy[:, 1])))
stem_width  = 0.25 * min(np.ptp(xy[:, 0]), np.ptp(xy[:, 1]))

# Restrict to crown points
mask_crown = z > stem_base_z
Vc = vertices[mask_crown]
zc = Vc[:, 2]
xyc = Vc[:, :2]

# Slice into 3 crown layers
z0 = stem_base_z
z1 = z0 + crown_height / 3
z2 = z0 + 2 * crown_height / 3

def slice_diameter(z_low, z_high):
    m = (zc >= z_low) & (zc < z_high)
    if not np.any(m):
        return 0.0
    sl = xyc[m]
    return float(max(np.ptp(sl[:, 0]), np.ptp(sl[:, 1])))

c = slice_diameter(z0, z1)
b = slice_diameter(z1, z2)
a = slice_diameter(z2, z.max() + 1e-6)

# Crown shape & angle
if a < b < c:
    crown_shape  = 'conical'
    branch_angle = 45.0
elif a > b > c:
    crown_shape  = 'inverse_conical'
    branch_angle = 135.0
elif abs(a - b) < 1e-2 and abs(b - c) < 1e-2:
    crown_shape  = 'cylindrical'
    branch_angle = 70.0
else:
    crown_shape  = 'spherical'
    branch_angle = 80.0

# Other parameters
length_fraction    = 0.45
branch_spacing     = 1.0
primary_branches   = int(crown_width / branch_spacing)
secondary_branches = int(primary_branches * 0.75)
tertiary_branches  = int(secondary_branches * 0.75)
leaf_shape         = 'oval'
leaves             = 150

# Output
print("\nParameters (Rutzinger et al. 2010):")
print(f"tree_height        = {tree_height:.3f} m")
print(f"stem_height        = {stem_base_z - z.min():.3f} m")
print(f"crown_width        = {crown_width:.3f} m")
print(f"stem_width         = {stem_width:.3f} m")
print(f"a (top)            = {a:.3f} m")
print(f"b (middle)         = {b:.3f} m")
print(f"c (bottom)         = {c:.3f} m")
print(f"crown_shape        = {crown_shape}")
print(f"branch_angle (α)   = {branch_angle:.1f}°")
print(f"length_fraction    = {length_fraction:.2f}")
print(f"primary_branches   = {primary_branches}")
print(f"secondary_branches = {secondary_branches}")
print(f"tertiary_branches  = {tertiary_branches}")
print(f"leaf_shape         = {leaf_shape}")
print(f"leaves             = {leaves}")
