import open3d as o3d
file_path = 'point_clouds/dijon_9_reformatted.ply'
# o3d.visualization.draw_geometries([o3d.io.read_point_cloud('point_clouds/detected_trees_combined_reformatted.ply')])
# o3d.visualization.draw_geometries([o3d.io.read_point_cloud('point_clouds/dijon_9_fixed.ply')])
# o3d.visualization.draw_geometries([o3d.io.read_point_cloud('detected_trees/detected_trees_colored.ply')])
# o3d.visualization.draw_geometries([o3d.io.read_point_cloud('reclustered_trees/trees_reclustered.ply')])
# o3d.visualization.draw_geometries([o3d.io.read_point_cloud('reclustered_trees/tree_13.ply')])
o3d.visualization.draw_geometries([o3d.io.read_point_cloud(file_path)])
