"""Open a PLY point cloud or triangle mesh."""
import argparse
import os
from pathlib import Path

import numpy as np
import open3d as o3d
from matplotlib import colormaps


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('file', type=Path)
    parser.add_argument('--preserve-colors', action='store_true')
    args = parser.parse_args()
    path = args.file.resolve(strict=True)
    # Open3D on Windows may not handle non-ASCII parent paths directly.
    os.chdir(path.parent)
    with path.open('rb') as stream:
        header=[]
        while True:
            line=stream.readline()
            if not line: raise ValueError('Invalid PLY header')
            header.append(line)
            if line.strip()==b'end_header':break
    has_faces=any(line.startswith(b'element face ') and int(line.split()[-1])>0 for line in header)
    cloud = o3d.io.read_triangle_mesh(path.name) if has_faces else o3d.io.read_point_cloud(path.name)
    points = np.asarray(cloud.vertices if has_faces else cloud.points)
    if not len(points):
        raise ValueError('Point cloud is empty or could not be read')
    has_colors = cloud.has_vertex_colors() if has_faces else cloud.has_colors()
    if not args.preserve_colors or not has_colors:
        z = points[:, 2]
        low, high = np.percentile(z, [1, 99])
        colors = colormaps['turbo'](np.clip((z-low) / max(high-low, 1e-9), 0, 1))[:, :3]
        if has_faces: cloud.vertex_colors = o3d.utility.Vector3dVector(colors)
        else: cloud.colors = o3d.utility.Vector3dVector(colors)
    if has_faces and not cloud.has_vertex_normals(): cloud.compute_vertex_normals()
    print(f'{len(points)} vertices; '+('mesh' if has_faces else 'point cloud')+'; '+
          ('original colors' if args.preserve_colors and has_colors else 'depth colors'), flush=True)
    o3d.visualization.draw_geometries([cloud], window_name='3D preview')


if __name__ == '__main__':
    main()
