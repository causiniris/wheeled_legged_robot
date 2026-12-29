from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
import webbrowser


class Panel(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/":
            return self.send_error(404)
        html = Path(__file__).with_name("panel.html").read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(html)))
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(html)


if __name__ == "__main__":
    with HTTPServer(("127.0.0.1", 0), Panel) as server:
        url = "http://127.0.0.1:%d/" % server.server_port
        print(url, flush=True)
        webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
