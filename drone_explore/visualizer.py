"""Web 3D Visualizer — browser-based real-time exploration visualization.

References:
  [12] rosbridge_suite — WebSocket bridge between ROS and browser.

Provides a WebSocket server that pushes exploration state to a Three.js
frontend. Displays 3D occupancy map, drone position, planned path,
and frontier points in real-time.
"""
import json
import os
import threading
from http.server import HTTPServer, SimpleHTTPRequestHandler

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    import websocket_server
    HAS_WS = True
except ImportError:
    HAS_WS = False


class VisualizerNode(Node):
    """ROS2 node for web-based 3D visualization.

    Subscribes to all exploration topics and pushes state updates
    to connected browser clients via WebSocket.
    """

    def __init__(self):
        super().__init__('visualizer')

        # Parameters
        self.declare_parameter('web_port', 8080)
        self.declare_parameter('update_rate', 5.0)

        port = self.get_parameter('web_port').value
        rate = self.get_parameter('update_rate').value

        # State (latest from each topic)
        self.state = {
            'map': {},
            'frontiers': [],
            'path': [],
            'drone': {'position': [0, 0, 0], 'phase': 'idle'},
            'explorer': {'phase': 'idle', 'target': None},
            'obstacles': [],
        }

        # Subscribers
        self.create_subscription(String, '/explore/map', self._map_cb, 10)
        self.create_subscription(String, '/explore/frontiers', self._frontier_cb, 10)
        self.create_subscription(String, '/explore/path', self._path_cb, 10)
        self.create_subscription(String, '/explore/drone_state', self._drone_cb, 10)
        self.create_subscription(String, '/explore/explorer_state', self._explorer_cb, 10)
        self.create_subscription(String, '/explore/obstacles', self._obstacle_cb, 10)

        # WebSocket server
        self.ws_clients = []
        self.ws_server = None
        if HAS_WS:
            self._start_ws_server(port)
        else:
            self.get_logger().warn(
                'websocket_server not installed, visualization disabled. '
                'Install with: pip install websocket-server')

        # Push state to clients periodically
        self.create_timer(1.0 / rate, self._push_state)

        self.get_logger().info(
            f'Visualizer started on port {port} (rate={rate}Hz)')

    def _map_cb(self, msg: String):
        try:
            self.state['map'] = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _frontier_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.state['frontiers'] = data.get('frontiers', [])
        except json.JSONDecodeError:
            pass

    def _path_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.state['path'] = data.get('path', [])
        except json.JSONDecodeError:
            pass

    def _drone_cb(self, msg: String):
        try:
            self.state['drone'] = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _explorer_cb(self, msg: String):
        try:
            self.state['explorer'] = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _obstacle_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.state['obstacles'] = data.get('obstacles', [])
        except json.JSONDecodeError:
            pass

    def _start_ws_server(self, port):
        """Start WebSocket server in background thread."""
        if not HAS_WS:
            return

        def run_server():
            self.ws_server = websocket_server.WebsocketServer(port=port)
            self.ws_server.set_fn_new_client(self._on_ws_connect)
            self.ws_server.set_fn_client_left(self._on_ws_disconnect)
            self.ws_server.run_forever()

        thread = threading.Thread(target=run_server, daemon=True)
        thread.start()
        self.get_logger().info(f'WebSocket server started on port {port}')

    def _on_ws_connect(self, client, server):
        self.ws_clients.append(client)
        self.get_logger().info(f'Client connected: {client["id"]}')

    def _on_ws_disconnect(self, client, server):
        if client in self.ws_clients:
            self.ws_clients.remove(client)
        self.get_logger().info(f'Client disconnected: {client["id"]}')

    def _push_state(self):
        """Push current state to all connected WebSocket clients."""
        if not self.ws_clients or not HAS_WS:
            return

        payload = json.dumps(self.state)
        for client in list(self.ws_clients):
            try:
                self.ws_server.send_message(client, payload)
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = VisualizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
