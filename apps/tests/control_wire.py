# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Independent fixtures for injecting complete or torn Control frames."""

from contextlib import contextmanager
from socketserver import BaseRequestHandler, ThreadingUnixStreamServer
from struct import pack
from threading import Thread

if not __debug__:
    raise SystemExit("CI verification scripts must not run under Python optimized mode (-O)")


def packet(payload: bytes, missing: int = 0) -> bytes:
    return pack(">I", 1 + len(payload) + missing) + b"\x01" + payload


@contextmanager
def listen(path, handle):
    class Handler(BaseRequestHandler):
        def handle(self):
            handle(self.request)

    class Provider(ThreadingUnixStreamServer):
        daemon_threads = True

    with Provider(str(path), Handler) as provider:
        worker = Thread(target=provider.serve_forever)
        worker.start()
        try:
            yield path
        finally:
            provider.shutdown()
            worker.join()
            path.unlink()
