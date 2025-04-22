import open3d as o3d
import numpy as np
import os
import colorsys
from sklearn.cluster import DBSCAN

def recluster_point_cloud(input_file="point_clouds/detected_trees_colored.ply", 
                          output_dir="reclustered_trees",
                          eps=0.5,
                          min_points=15,
                          min_tree_size=200,
                          visualize=True):
    """
    Modified version that centers each tree at (0,0,0) when saving individual files
    """
    os.makedirs(output_dir, exist_ok=True)
    
    print("Loading existing point cloud...")
    pcd = o3d.io.read_point_cloud(input_file)
    if len(pcd.points) == 0:
        raise ValueError("Empty point cloud - check file path")
    print(f"Loaded {len(pcd.points)} points")
    
    points = np.asarray(pcd.points)
    
    print(f"Performing additional clustering (eps={eps}, min_points={min_points})...")
    labels = np.array(pcd.cluster_dbscan(eps=eps, min_points=min_points, print_progress=True))
    
    unique_labels = np.unique(labels)
    valid_labels = unique_labels[unique_labels >= 0]
    num_clusters = len(valid_labels)
    print(f"✓ Found {num_clusters} clusters")
    
    print("\nCLUSTER POINT COUNTS:")
    cluster_sizes = []
    for i, label in enumerate(valid_labels):
        cluster_size = np.sum(labels == label)
        cluster_sizes.append((label, cluster_size))
        print(f"  Cluster #{i+1} (label {label}): {cluster_size} points")
    
    large_clusters = [(label, size) for label, size in cluster_sizes if size >= min_tree_size]
    print(f"\nAfter filtering: {len(large_clusters)} clusters with at least {min_tree_size} points")
    
    tree_clusters = []
    for label, _ in large_clusters:
        cluster_indices = np.where(labels == label)[0]
        cluster_points = points[cluster_indices]
        
        z_min = np.min(cluster_points[:, 2])
        z_max = np.max(cluster_points[:, 2])
        height = z_max - z_min
        
        xy_points = cluster_points[:, 0:2]
        x_range = np.ptp(xy_points[:, 0])
        y_range = np.ptp(xy_points[:, 1])
        footprint = max(x_range, y_range)
        
        hw_ratio = height / max(footprint, 0.1)
        is_tree_like = height > 2.0 and hw_ratio > 0.5
        
        if is_tree_like:
            tree_clusters.append({
                'label': label,
                'points': cluster_points,
                'size': len(cluster_points),
                'height': height,
                'hw_ratio': hw_ratio
            })
    
    print(f"Identified {len(tree_clusters)} tree-like clusters")
    
    def get_distinct_colors(n):
        return [colorsys.hsv_to_rgb(i/n, 0.8, 0.9) for i in range(n)]
    
    distinct_colors = get_distinct_colors(len(tree_clusters))
    
    tree_pcds = []
    for i, tree in enumerate(tree_clusters):
        # Center the tree at (0,0,0)
        centroid = np.mean(tree['points'], axis=0)
        centered_points = tree['points'] - centroid
        
        # Create and save centered tree
        centered_pcd = o3d.geometry.PointCloud()
        centered_pcd.points = o3d.utility.Vector3dVector(centered_points)
        centered_pcd.paint_uniform_color(distinct_colors[i])
        
        tree_file = os.path.join(output_dir, f"tree_{i+1}.ply")
        o3d.io.write_point_cloud(tree_file, centered_pcd)
        
        # Keep original position for combined visualization
        original_pcd = o3d.geometry.PointCloud()
        original_pcd.points = o3d.utility.Vector3dVector(tree['points'])
        original_pcd.paint_uniform_color(distinct_colors[i])
        tree_pcds.append(original_pcd)
        
        print(f"  Tree #{i+1}: Points={tree['size']}, Height={tree['height']:.2f}m, H/W={tree['hw_ratio']:.2f}")

    if tree_pcds:
        combined_pcd = o3d.geometry.PointCloud()
        all_points = np.vstack([np.asarray(pcd.points) for pcd in tree_pcds])
        all_colors = np.vstack([np.asarray(pcd.colors) for pcd in tree_pcds])
        
        combined_pcd.points = o3d.utility.Vector3dVector(all_points)
        combined_pcd.colors = o3d.utility.Vector3dVector(all_colors)
        
        output_file = os.path.join(output_dir, "trees_reclustered.ply")
        o3d.io.write_point_cloud(output_file, combined_pcd)
        print(f"\nSaved filtered tree clusters to {output_file}")
        
        if visualize:
            o3d.visualization.draw_geometries([combined_pcd],
                                             window_name="Filtered Tree Clusters",
                                             width=1280, height=720)
    else:
        print("No trees identified after filtering!")
    
    return combined_pcd if tree_pcds else None

if __name__ == "__main__":
    input_file = "point_clouds/detected_trees_colored.ply"
    min_tree_size = 700
    result = recluster_point_cloud(
        input_file=input_file,
        output_dir="reclustered_trees",
        eps=0.5,
        min_points=15,
        min_tree_size=min_tree_size,
        visualize=True
    )
    print("Reclustering complete!")
