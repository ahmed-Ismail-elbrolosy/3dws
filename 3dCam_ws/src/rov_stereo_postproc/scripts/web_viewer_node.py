#!/usr/bin/env python3
"""Three.js web viewer node — serves mesh/cloud files on localhost:8080."""

import os
import socket
import threading
import webbrowser
from http.server import HTTPServer, SimpleHTTPRequestHandler
from functools import partial

import rclpy
from rclpy.node import Node
from rov_stereo_interfaces.srv import OpenViewer
from ament_index_python.packages import get_package_share_directory


class WebViewerNode(Node):
    def __init__(self):
        super().__init__('web_viewer_node')

        self.declare_parameter('port', 8080)
        self.declare_parameter('host', '0.0.0.0')
        self.port = self.get_parameter('port').get_parameter_value().integer_value
        self.host = self.get_parameter('host').get_parameter_value().string_value

        # Get www directory from package share
        try:
            pkg_share = get_package_share_directory('rov_stereo_postproc')
            self.www_dir = os.path.join(pkg_share, 'www')
        except Exception:
            self.www_dir = os.path.join(os.path.dirname(__file__), '..', 'www')

        self.current_file = None
        self.server = None
        self.server_thread = None

        self.open_viewer_srv = self.create_service(
            OpenViewer, '/rov/stereo/postproc/open_viewer', self.handle_open_viewer)

        # Start HTTP server
        self._start_server()

        self.get_logger().info(f'Web viewer node started on http://{self.host}:{self.port}')

    def _start_server(self):
        """Start the HTTP server in a background thread."""
        handler = partial(ViewerHandler, directory=self.www_dir, node=self)

        class ReusableHTTPServer(HTTPServer):
            allow_reuse_address = True
            def server_bind(self):
                self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                super().server_bind()

        self.server = ReusableHTTPServer((self.host, self.port), handler)
        self.server_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.server_thread.start()

    def handle_open_viewer(self, request, response):
        file_path = request.file_path

        if not file_path or not os.path.exists(file_path):
            response.success = False
            response.message = f'File not found: {file_path}'
            return response

        # Symlink the file into www directory for serving
        link_name = 'current_model' + os.path.splitext(file_path)[1]
        link_path = os.path.join(self.www_dir, link_name)

        try:
            if os.path.exists(link_path):
                os.remove(link_path)
            os.symlink(os.path.abspath(file_path), link_path)
        except OSError as e:
            # If symlink fails, copy instead
            import shutil
            shutil.copy2(file_path, link_path)

        self.current_file = link_name

        url = f'http://localhost:{self.port}/index.html?file={link_name}'
        webbrowser.open(url)

        response.success = True
        response.message = f'Opened {file_path} in browser at {url}'
        self.get_logger().info(response.message)
        return response


class ViewerHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, directory=None, node=None, **kwargs):
        self.node = node
        super().__init__(*args, directory=directory, **kwargs)

    def log_message(self, format, *args):
        pass  # Silence HTTP logs


def main(args=None):
    rclpy.init(args=args)
    node = WebViewerNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
