import http.server
import os
import statistics
import subprocess
import sys
import threading
import time


class Gateway(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        assert self.path == "/api/v1/mode"
        self.send_response(200)
        self.end_headers()
        self.wfile.write(b'{"mode":"teleop_avoid"}')
    def log_message(self, *args):
        pass

server = http.server.HTTPServer(("127.0.0.1", 0), Gateway)
threading.Thread(target=server.serve_forever, daemon=True).start()
exe = sys.argv[1]
print("bytes", os.stat(exe).st_size)
for name, args in [("help", ["--help"]), ("status", ["status", "--gateway", f"http://127.0.0.1:{server.server_port}"])]:
    times = []
    for _ in range(51):
        begin = time.perf_counter_ns()
        subprocess.run([exe, *args], stdout=subprocess.DEVNULL, check=True)
        times.append((time.perf_counter_ns() - begin) / 1e6)
    print(f"{name}: first {times[0]:.3f} ms; following 50 fresh processes: median {statistics.median(times[1:]):.3f} ms, p95 {sorted(times[1:])[47]:.3f} ms")
server.shutdown()
