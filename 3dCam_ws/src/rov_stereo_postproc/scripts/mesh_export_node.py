#!/usr/bin/env python3
"""Mesh export node — generates meshes from point clouds and saves to disk."""

import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from rov_stereo_interfaces.srv import ExportMesh, ExportCloud
import numpy as np
import struct


class MeshExportNode(Node):
    def __init__(self):
        super().__init__('mesh_export_node')

        self.declare_parameter('default_output_dir', os.path.expanduser('~/rov_exports'))
        self.output_dir = self.get_parameter('default_output_dir').get_parameter_value().string_value
        os.makedirs(self.output_dir, exist_ok=True)

        self.latest_cloud = None
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1)
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/rov/stereo/cloud_filtered',
            self.cloud_callback, sensor_qos)

        self.export_mesh_srv = self.create_service(
            ExportMesh, '/rov/stereo/postproc/export_mesh', self.handle_export_mesh)
        self.export_cloud_srv = self.create_service(
            ExportCloud, '/rov/stereo/postproc/export_cloud', self.handle_export_cloud)

        self.get_logger().info(f'Mesh export node started (output: {self.output_dir})')

    def cloud_callback(self, msg):
        self.latest_cloud = msg

    def handle_export_cloud(self, request, response):
        if self.latest_cloud is None:
            response.success = False
            response.message = 'No point cloud data available yet'
            return response

        fmt = request.format if request.format else 'ply'
        output_path = request.output_path if request.output_path else \
            os.path.join(self.output_dir, f'cloud_export.{fmt}')

        try:
            points = self._parse_pointcloud2(self.latest_cloud)
            if fmt == 'ply':
                self._write_ply(output_path, points)
            else:
                response.success = False
                response.message = f'Unsupported format: {fmt}'
                return response

            response.success = True
            response.message = f'Exported {len(points)} points'
            response.file_path = output_path
            self.get_logger().info(f'Cloud exported to {output_path} ({len(points)} points)')
        except Exception as e:
            response.success = False
            response.message = str(e)
            self.get_logger().error(f'Cloud export failed: {e}')

        return response

    def handle_export_mesh(self, request, response):
        if self.latest_cloud is None:
            response.success = False
            response.message = 'No point cloud data available yet'
            return response

        fmt = request.format if request.format else 'ply'
        output_path = request.output_path if request.output_path else \
            os.path.join(self.output_dir, f'mesh_export.{fmt}')

        try:
            # Try open3d for mesh reconstruction
            import open3d as o3d
            points = self._parse_pointcloud2(self.latest_cloud)

            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points[:, :3])
            if points.shape[1] >= 6:
                pcd.colors = o3d.utility.Vector3dVector(points[:, 3:6] / 255.0)

            # Estimate normals
            pcd.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(
                radius=0.1, max_nn=30))

            # Poisson surface reconstruction
            mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
                pcd, depth=8)

            # Remove low-density vertices
            densities = np.asarray(densities)
            density_threshold = np.quantile(densities, 0.05)
            vertices_to_remove = densities < density_threshold
            mesh.remove_vertices_by_mask(vertices_to_remove)

            if fmt == 'ply':
                o3d.io.write_triangle_mesh(output_path, mesh)
            elif fmt == 'obj':
                o3d.io.write_triangle_mesh(output_path, mesh)
            else:
                response.success = False
                response.message = f'Unsupported format: {fmt}'
                return response

            response.success = True
            response.num_vertices = len(mesh.vertices)
            response.num_faces = len(mesh.triangles)
            response.file_path = output_path
            response.message = f'Mesh: {response.num_vertices} verts, {response.num_faces} faces'
            self.get_logger().info(f'Mesh exported to {output_path}')

        except ImportError:
            response.success = False
            response.message = 'open3d not installed. Run: pip install open3d'
            self.get_logger().error(response.message)
        except Exception as e:
            response.success = False
            response.message = str(e)
            self.get_logger().error(f'Mesh export failed: {e}')

        return response

    def _parse_pointcloud2(self, msg):
        """Parse PointCloud2 to numpy array of [x, y, z, r, g, b]."""
        points = []
        point_step = msg.point_step
        data = msg.data

        # Find field offsets
        offsets = {}
        for field in msg.fields:
            offsets[field.name] = (field.offset, field.datatype)

        for i in range(msg.width * msg.height):
            base = i * point_step
            x = struct.unpack_from('f', data, base + offsets['x'][0])[0]
            y = struct.unpack_from('f', data, base + offsets['y'][0])[0]
            z = struct.unpack_from('f', data, base + offsets['z'][0])[0]

            if np.isnan(x) or np.isnan(y) or np.isnan(z):
                continue

            r, g, b = 128, 128, 128
            if 'rgb' in offsets:
                rgb_packed = struct.unpack_from('f', data, base + offsets['rgb'][0])[0]
                rgb_int = struct.unpack('I', struct.pack('f', rgb_packed))[0]
                r = (rgb_int >> 16) & 0xFF
                g = (rgb_int >> 8) & 0xFF
                b = rgb_int & 0xFF

            points.append([x, y, z, r, g, b])

        return np.array(points, dtype=np.float64)

    def _write_ply(self, path, points):
        """Write points [x,y,z,r,g,b] to PLY file."""
        with open(path, 'w') as f:
            f.write('ply\n')
            f.write('format ascii 1.0\n')
            f.write(f'element vertex {len(points)}\n')
            f.write('property float x\nproperty float y\nproperty float z\n')
            f.write('property uchar red\nproperty uchar green\nproperty uchar blue\n')
            f.write('end_header\n')
            for p in points:
                f.write(f'{p[0]:.6f} {p[1]:.6f} {p[2]:.6f} '
                        f'{int(p[3])} {int(p[4])} {int(p[5])}\n')


def main(args=None):
    rclpy.init(args=args)
    node = MeshExportNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
