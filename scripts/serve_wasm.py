#!/usr/bin/env python3
"""Serve the browser build with the headers WebAssembly threads need.

ArduPilot's wasm board uses pthreads => SharedArrayBuffer => the page must be
cross-origin isolated (COOP: same-origin, COEP: require-corp).

    python3 scripts/serve_wasm.py <dir> [port]     # then open http://127.0.0.1:8000/
"""
import functools
import http.server
import sys


class Handler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map,
                      ".wasm": "application/wasm", ".js": "text/javascript", ".parm": "text/plain"}

    def end_headers(self):
        self.send_header("Cross-Origin-Opener-Policy", "same-origin")
        self.send_header("Cross-Origin-Embedder-Policy", "require-corp")
        self.send_header("Cache-Control", "no-cache")
        super().end_headers()


if __name__ == "__main__":
    root = sys.argv[1] if len(sys.argv) > 1 else "."
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 8000
    h = functools.partial(Handler, directory=root)
    print(f"serving {root} on http://127.0.0.1:{port}/ (cross-origin isolated)")
    http.server.ThreadingHTTPServer(("127.0.0.1", port), h).serve_forever()
