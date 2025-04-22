import open3d as o3d
import numpy as np
import os
from sklearn.cluster import DBSCAN
import colorsys

def detect_trees_colored(input_file,
                         output_dir="point_clouds",
                         visualize=True):
    # Create output directory
    os.makedirs(output_dir, exist_ok=True)
    
    # Load point cloud
    print("Loading point cloud...")
    pcd = o3d.io.read_point_cloud(input_file)
    if len(pcd.points) == 0:
        raise ValueError("Empty point cloud - check file path")
    print(f"Loaded {len(pcd.points)} points")
    
    # Preprocessing
    print("Preprocessing point cloud...")
    pcd_down = pcd.voxel_down_sample(voxel_size=0.1)
    points = np.asarray(pcd_down.points)
    
    # Ground removal using RANSAC
    print("Finding ground plane...")
    plane_model, inliers = pcd_down.segment_plane(distance_threshold=0.3,
                                                 ransac_n=3,
                                                 num_iterations=1000)
    
    # Extract ground height for reference
    ground_points = points[inliers]
    ground_height = np.median(ground_points[:, 2])
    print(f"Ground height detected at z={ground_height:.2f}")
    
    # Remove ground points
    non_ground_pcd = pcd_down.select_by_index(inliers, invert=True)
    non_ground_points = np.asarray(non_ground_pcd.points)
    print(f"Removed {len(inliers)} ground points, {len(non_ground_points)} points remaining")
    
    # Height filtering - exclude points too high or too low
    min_height = ground_height - 0.5
    max_height = ground_height + 25.0  # Most trees won't be taller than 25m
    
    height_mask = (non_ground_points[:, 2] > min_height) & (non_ground_points[:, 2] < max_height)
    filtered_points = non_ground_points[height_mask]
    print(f"Height filtering: {len(filtered_points)} points remaining")
    
    # Use sklearn's DBSCAN for clustering
    print("Clustering points...")
    db = DBSCAN(eps=0.8, min_samples=30, n_jobs=-1).fit(filtered_points)
    labels = db.labels_
    
    # Get unique labels (excluding noise points labeled as -1)
    unique_labels = np.unique(labels)
    unique_labels = unique_labels[unique_labels != -1]
    
    print(f"Found {len(unique_labels)} potential clusters")
    
    # NEW ADDITION: Print point count for each cluster
    print("\nCLUSTER POINT COUNTS:")
    for i, label in enumerate(unique_labels):
        cluster_points = filtered_points[labels == label]
        print(f"Cluster #{i+1} (label {label}): {len(cluster_points)} points")
    print("")
    
    # Process each cluster
    tree_count = 0
    tree_pcds = []
    tree_info = []
    
    # Track tallest tree
    tallest_tree_idx = -1
    tallest_tree_height = 0
    
    # Generate distinct colors using HSV color space
    def get_distinct_colors(n):
        colors = []
        for i in range(n):
            hue = i / n
            saturation = 0.8
            value = 0.9
            r, g, b = colorsys.hsv_to_rgb(hue, saturation, value)
            colors.append([r, g, b])
        return colors
    
    # Get colors in advance
    max_colors_needed = len(unique_labels)
    distinct_colors = get_distinct_colors(max_colors_needed)
    
    for label_idx, label in enumerate(unique_labels):
        # Get points for this cluster
        cluster_indices = np.where(labels == label)[0]
        cluster_points = filtered_points[cluster_indices]
        
        # Skip if too few points
        if len(cluster_points) < 50:
            continue
            
        # Height analysis
        heights = cluster_points[:, 2] - ground_height
        cluster_height = np.max(heights)
        
        # Get horizontal extents
        xy_points = cluster_points[:, 0:2]
        try:
            from scipy.spatial import ConvexHull
            hull = ConvexHull(xy_points)
            hull_area = hull.volume  # In 2D, volume is actually area
        except:
            # If convex hull fails, approximate with min/max
            x_range = np.max(xy_points[:, 0]) - np.min(xy_points[:, 0])
            y_range = np.max(xy_points[:, 1]) - np.min(xy_points[:, 1])
            hull_area = x_range * y_range
        
        # Height-to-width ratio (trees are taller than wide)
        width_estimate = np.sqrt(hull_area)
        height_width_ratio = cluster_height / max(width_estimate, 0.1)
        
        # Vertical distribution analysis
        z_min = np.min(cluster_points[:, 2])
        z_max = np.max(cluster_points[:, 2])
        z_range = z_max - z_min
        
        # Separate into trunk and canopy
        trunk_threshold = z_min + 0.2 * z_range
        canopy_threshold = z_min + 0.4 * z_range
        
        trunk_points = cluster_points[cluster_points[:, 2] < trunk_threshold]
        canopy_points = cluster_points[cluster_points[:, 2] > canopy_threshold]
        
        # Trunk and canopy analysis
        if len(trunk_points) > 10:
            trunk_xy = trunk_points[:, 0:2]
            trunk_diameter = 2 * max(np.std(trunk_xy[:, 0]), np.std(trunk_xy[:, 1]))
        else:
            trunk_diameter = float('inf')
            
        if len(canopy_points) > 10:
            canopy_xy = canopy_points[:, 0:2]
            canopy_diameter = 2 * max(np.std(canopy_xy[:, 0]), np.std(canopy_xy[:, 1]))
            canopy_trunk_ratio = canopy_diameter / max(trunk_diameter, 0.1) if trunk_diameter < float('inf') else 0
        else:
            canopy_diameter = 0
            canopy_trunk_ratio = 0
        
        # Vertical section analysis
        sections = 5
        section_counts = np.zeros(sections)
        section_height = z_range / sections
        
        for i in range(sections):
            section_min = z_min + i * section_height
            section_max = z_min + (i + 1) * section_height
            section_mask = (cluster_points[:, 2] >= section_min) & (cluster_points[:, 2] < section_max)
            section_counts[i] = np.sum(section_mask)
        
        # Calculate vertical distribution ratio
        if sum(section_counts) > 0:
            upper_ratio = sum(section_counts[2:]) / sum(section_counts)
        else:
            upper_ratio = 0
            
        # Tree detection criteria
        is_tree = (cluster_height > 2.0 and  # Taller than 2m
                  height_width_ratio > 1.0 and  # Taller than wide
                  (canopy_trunk_ratio > 1.2 or upper_ratio > 0.5) and  # Wider canopy OR more points in upper half
                  len(cluster_points) > 100)  # Sufficient point density
        
        # For tree clusters
        if is_tree:
            # Create point cloud for this tree
            tree_pcd = o3d.geometry.PointCloud()
            tree_pcd.points = o3d.utility.Vector3dVector(cluster_points)
            
            # Assign a unique color to this tree
            color_idx = tree_count % len(distinct_colors)
            tree_color = distinct_colors[color_idx]
            tree_pcd.paint_uniform_color(tree_color)
            
            # Save reference to this tree
            tree_pcds.append(tree_pcd)
            tree_info.append({
                'id': tree_count,
                'points': len(cluster_points),
                'height': cluster_height,
                'color': tree_color,
                'original_points': cluster_points  # Store original points for later modification
            })
            
            # Check if this is the tallest tree found so far
            if cluster_height > tallest_tree_height:
                tallest_tree_height = cluster_height
                tallest_tree_idx = tree_count
            
            tree_count += 1
            print(f"Tree {tree_count}: Height={cluster_height:.2f}m, "
                  f"H/W Ratio={height_width_ratio:.2f}, "
                  f"Points={len(cluster_points)}")
    
    # NEW ADDITION: Add height to tallest tree
    if tallest_tree_idx >= 0:
        print(f"\nFound tallest tree: #{tallest_tree_idx+1} with height {tallest_tree_height:.2f}m")
        
        # Get info for tallest tree
        tallest_tree_info = tree_info[tallest_tree_idx]
        original_points = tallest_tree_info['original_points'].copy()
        
        # Add height to the tallest tree (+0.5m)
        # Use a gradient approach - points higher up get more increase
        zmin = np.min(original_points[:, 2])
        zmax = np.max(original_points[:, 2])
        z_range = zmax - zmin
        
        # Calculate percent of height for each point
        normalized_heights = (original_points[:, 2] - zmin) / z_range
        # Apply more increase to points higher up in the tree
        height_additions = normalized_heights * 0.5
        
        # Add the calculated increase to each point
        modified_points = original_points.copy()
        modified_points[:, 2] += height_additions
        
        # Create new point cloud with modified height
        new_tallest_tree = o3d.geometry.PointCloud()
        new_tallest_tree.points = o3d.utility.Vector3dVector(modified_points)
        new_tallest_tree.paint_uniform_color(tallest_tree_info['color'])
        
        # Replace the old tree with the modified one
        tree_pcds[tallest_tree_idx] = new_tallest_tree
        
        # Calculate new height
        new_height = np.max(modified_points[:, 2]) - np.min(modified_points[:, 2])
        print(f"Increased tallest tree height from {tallest_tree_height:.2f}m to {new_height:.2f}m (+0.5m)")
    
    # Create and save the combined tree point cloud with different colors
    if tree_pcds:
        # Combine all trees with their unique colors
        combined_tree_pcd = o3d.geometry.PointCloud()
        all_points = []
        all_colors = []
        
        for tree_pcd in tree_pcds:
            points = np.asarray(tree_pcd.points)
            colors = np.asarray(tree_pcd.colors)
            
            all_points.append(points)
            all_colors.append(colors)
        
        combined_points = np.vstack(all_points)
        combined_colors = np.vstack(all_colors)
        
        combined_tree_pcd.points = o3d.utility.Vector3dVector(combined_points)
        combined_tree_pcd.colors = o3d.utility.Vector3dVector(combined_colors)
        
        # Save combined result
        output_file = os.path.join(output_dir, "detected_trees_colored.ply")
        o3d.io.write_point_cloud(output_file, combined_tree_pcd)
        print(f"\nDetected {tree_count} trees with unique colors and saved to {output_file}")
        
        # Visualize if requested
        if visualize:
            # Add ground plane for context
            ground_pcd = o3d.geometry.PointCloud()
            ground_pcd.points = o3d.utility.Vector3dVector(ground_points)
            ground_pcd.paint_uniform_color([0.8, 0.8, 0.8])  # Light gray
            
            geometries = [combined_tree_pcd]
            o3d.visualization.draw_geometries(geometries,
                                             window_name="Detected Trees (Multi-colored)",
                                             width=1280, height=720)
    else:
        print("No trees detected!")
    
    return tree_count, tree_pcds, combined_tree_pcd if tree_pcds else None

if __name__ == "__main__":
    input_file = "point_clouds/dijon_9_reformatted.ply"  # Update with your input file
    tree_count, tree_pcds, combined_pcd = detect_trees_colored(input_file)
    
    print(f"Detection complete! Found {tree_count} uniquely colored trees.")
    print("All trees saved in a single PLY file: point_clouds/detected_trees_colored.ply")
