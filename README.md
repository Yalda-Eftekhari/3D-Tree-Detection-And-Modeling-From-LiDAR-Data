# Tree3D Pipeline

This repository contains a full pipeline for detecting, extracting, visualizing, and parameterizing individual trees from large point cloud datasets. It leverages Open3D for point cloud processing and contains several scripts to reformat, detect, cluster, animate, and generate alpha-shape meshes from tree point clouds.

---

## Table of Contents

1. [Prerequisites](#prerequisites)
2. [Environment Setup](#environment-setup)
3. [Data Organization](#data-organization)
4. [Paris-Lille-3D Dataset](#paris-lille-3d-dataset)
5. [Pipeline Overview](#pipeline-overview)
   - [1. Reformat Point Cloud](#1-reformat-point-cloud)
   - [2. View PLY Files](#2-view-ply-files)
   - [3. Tree Detection](#3-tree-detection)
   - [4. Cluster Filtering](#4-cluster-filtering)
   - [5. Export Clusters](#5-export-clusters)
   - [6. Animation of Individual Trees](#6-animation-of-individual-trees)
   - [7. Alpha-Shape Mesh Generation](#7-alpha-shape-mesh-generation)
6. [Visualea Integration](#visualea-integration)
7. [Directory Structure](#directory-structure)
8. [License](#license)

---

## Prerequisites

- **Python** 3.10  
- **Conda** (or another virtual environment manager)  
- **Open3D** for point cloud processing  
- **NumPy**, **Matplotlib** for numerical operations and plotting  
- **plyfile**, **scikit-learn** for clustering and PLY I/O

---

## Environment Setup

```bash
conda create -n tree3d_env python=3.10 -y
conda activate tree3d_env
conda install numpy matplotlib -y
pip install open3d plyfile jupyter scikit-learn
```

---

## Data Organization

Place your raw LiDAR or point cloud `.ply` file in the `raw_point_clouds/` directory. Throughout the pipeline, intermediate and final outputs will be saved under `point_clouds/`, `reclustered_trees/`, and `turntable_outputs/`.

---

## Paris-Lille-3D Dataset

Paris-Lille-3D is a hand-labeled urban point cloud dataset captured by Mobile Laser Scanning in Paris and Lille, France.
It includes 50 classes for training and a 10-class test set for benchmarking segmentation and classification.

Ref: Roynard et al. (2018), Int. J. Robotics Research, 37(6): 545–557. DOI:10.1177/0278364918767506
```bibtex
@article{roynard2017parislille3d,
  author = {Xavier Roynard and Jean-Emmanuel Deschaud and François Goulette},
  title  = {Paris-Lille-3D: A large and high-quality ground-truth urban point cloud dataset for automatic segmentation and classification},
  journal= {The International Journal of Robotics Research},
  volume = {37},
  number = {6},
  pages  = {545-557},
  year   = {2018},
  doi    = {10.1177/0278364918767506}
}
```

---

## Pipeline Overview

### 1. Reformat Point Cloud

**Script**: `reformatting.py`  
**Purpose**: Converts raw `.ply` files into a clean, Open3D-compatible ASCII `.ply` format.  
**Output**: `point_clouds/dijon_9_reformatted.ply`

### 2. View PLY Files

**Script**: `view_ply.py`  
**Purpose**: Quick viewer for inspecting any PLY file in Open3D.  

### 3. Tree Detection

**Script**: `detect_trees.py`  
**Purpose**: Identifies trees using the following steps:
- Downsamples the cloud  
- Removes ground using RANSAC  
- Filters by height  
- Applies DBSCAN clustering  
- Evaluates cluster height/width ratio, canopy/trunk structure  
- Adds 0.5m to the tallest tree for stylization  

**Output**: `point_clouds/detected_trees_colored.ply` with uniquely colored trees.

### 4. Cluster Filtering

**Script**: `detect_continuation.py`  
**Purpose**: Filters clusters and retains only those with tree-like geometry:
- DBSCAN reclustering  
- Filters by minimum points, height/width ratio  
- Centers each tree to origin (0, 0, 0)

**Output**: One `.ply` per tree in `reclustered_trees/`, plus `trees_reclustered.ply`

### 5. Export Clusters

After filtering, each valid tree cluster is exported as:
```text
reclustered_trees/tree_1.ply
reclustered_trees/tree_2.ply
...
```

### 6. Animation of Individual Trees

**Script**: `animating_all_trees_separatly.py`  
**Purpose**: Generates 360° orbit animations and elevation sweeps:
- Renders each tree to `.gif` with azimuth + elevation motion  
- Uses `point_clouds/alpha_shape/*.ply` as input  
- Saves animations to `turntable_outputs/`

**Output**: `turntable_outputs/tree_1.gif`, etc.

### 7. Alpha-Shape Mesh Generation

**Script**: `alpha_shape.py`  
**Purpose**:
- Estimates normals  
- Builds alpha shape mesh  
- Saves mesh as `.ply`  
- Extracts mesh vertices into colored height point cloud  
- Computes parameters (tree height, crown width, stem width, branch angles, etc.) based on Rutzinger et al. (2010)

**Output**:
- `point_clouds/alpha_shape/alpha_shape_mesh_tree_*.ply`  
- `point_clouds/alpha_shape/simplified_tree_surface_tree_*.ply`

---

## Visualea Integration

The resulting simplified point clouds and alpha-shape meshes can be consumed by **Visualea** for procedural tree modeling. Global and order-level parameters (such as tree height, stem width, crown dimensions, crown shape, and branch angles) are calculated during the alpha shape stage and can be used in Visualea.

As an example, we applied this process to `tree_5` and created a corresponding Visualea configuration script saved in:
```text
visualea_tree_5_application.py
```
This script contains a tree-specific rule-based model using the Weber and Penn algorithm, initialized with real-world parameters extracted from the alpha-shaped mesh.

Additionally, another tree (`tree_18`) was modeled using Blender based on the pipeline's output, and the corresponding Blender project file is available at:
```text
blender_tree_18.blend1
```

---

## Directory Structure

```text
.
├── point_clouds/
│   ├── dijon_9_reformatted.ply
│   ├── dijon_9.ply
│   ├── detected_trees_colored.ply
│   └── alpha_shape/
│       ├── alpha_shape_mesh_tree_*.ply
│       └── simplified_tree_surface_tree_*.ply
├── reclustered_trees/
│   ├── tree_*.ply
├── turntable_outputs/
│   ├── tree_*.gif
├── reformatting.py
├── view_ply.py
├── detect_trees.py
├── detect_continuation.py
├── animating_all_trees_separatly.py
├── alpha_shape.py
└── README.md
```

---
