"""ROS 2 node: a small web page with Start, Pause, Resume, Skip and End buttons.

Typing ROS commands is not great during a tour, so this serves a page from
the tour laptop. Open ``http://<laptop-ip>:8080`` on a phone on the same
network. Every button publishes to ``/tour/command``; the page also shows
``/tour/status`` once a second. Uses only Python's built-in web server.
"""

import errno
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
import threading

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from tour_guide_tb4.commands import parse_command


class WebPanel(Node):
    """Serves the button page and forwards clicks to the tour controller."""

    def __init__(self):
        """Start the HTTP server in a background thread."""
        super().__init__('web_panel')
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        host = self.get_parameter('host').value
        port = self.get_parameter('port').value
        page = os.path.join(get_package_share_directory('tour_guide_tb4'), 'web', 'index.html')
        with open(page, 'rb') as f:
            self.page = f.read()
        self.status = b'{}'
        self.reply = ''
        self._reply_event = threading.Event()
        self._pub = self.create_publisher(String, 'tour/command', 10)
        self.create_subscription(String, 'tour/status', self._on_status, 10)
        self.create_subscription(String, 'tour/reply', self._on_reply, 10)
        try:
            self._server = ThreadingHTTPServer((host, port), self._handler_class())
        except OSError as error:
            if error.errno == errno.EADDRINUSE:
                self.get_logger().error(
                    f'Web panel port {port} is in use. Check its owner with ss -ltnp '
                    'or pass web_port:=<free-port> to the tour launch.')
            raise
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Tour buttons at http://{host}:{port}/')

    def _on_status(self, msg: String) -> None:
        self.status = msg.data.encode()

    def _on_reply(self, msg: String) -> None:
        self.reply = msg.data
        self._reply_event.set()

    def send(self, text: str) -> str:
        """Publish a command and wait briefly for the controller's reply."""
        try:
            parse_command(text)
        except ValueError as error:
            return f'Error: {error}'
        self._reply_event.clear()
        self._pub.publish(String(data=text))
        if self._reply_event.wait(timeout=2.0):
            return self.reply
        return 'Sent (no reply from the tour controller yet).'

    def _handler_class(self):
        panel = self

        class Handler(BaseHTTPRequestHandler):
            def _write(self, code: int, body: bytes, kind: str) -> None:
                self.send_response(code)
                self.send_header('Content-Type', kind)
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):  # noqa: N802 (name required by BaseHTTPRequestHandler)
                if self.path in ('/', '/index.html'):
                    self._write(200, panel.page, 'text/html; charset=utf-8')
                elif self.path == '/status':
                    self._write(200, panel.status, 'application/json')
                else:
                    self._write(404, b'not found', 'text/plain')

            def do_POST(self):  # noqa: N802
                if self.path != '/command':
                    self._write(404, b'not found', 'text/plain')
                    return
                length = min(int(self.headers.get('Content-Length', 0)), 200)
                text = self.rfile.read(length).decode('utf-8', 'replace').strip()
                reply = panel.send(text)
                self._write(200, reply.encode(), 'text/plain; charset=utf-8')

            def log_message(self, fmt, *args):
                panel.get_logger().debug(fmt % args)

        return Handler

    def shutdown(self) -> None:
        """Stop the web server."""
        self._server.shutdown()
        self._server.server_close()


def main(args=None):
    """Entry point for ``ros2 run tour_guide_tb4 web_panel``."""
    rclpy.init(args=args)
    node = WebPanel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
