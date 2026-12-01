"""WebSocket stream server for the external PC (RFC 6455, JSON text frames).

Runs its own asyncio event loop in a daemon thread so network I/O never blocks the Bridge
handlers or the sensor path. Each client gets a small bounded queue; a slow client loses
its oldest messages instead of growing memory. New clients receive a `hello` message and
the most recent scan, never an unbounded backlog.

Endpoints:
  ws://<board-ip>:<port>/radar   measurement stream (any path is accepted)
  http://<board-ip>:<port>/health JSON status (plain HTTP GET)
"""

import asyncio
import json
import logging
import threading
import time
from http import HTTPStatus

log = logging.getLogger("radar.stream")

CLIENT_QUEUE_SIZE = 16


class StreamServer:
    def __init__(self, host="0.0.0.0", port=8765, hello_factory=None, status_factory=None):
        self.host = host
        self.port = port
        self._hello_factory = hello_factory or (lambda: {"type": "hello"})
        self._status_factory = status_factory or (lambda: {})
        self._loop = None
        self._thread = None
        self._clients = set()
        self._latest_scan = None
        self._ready = threading.Event()
        self._stop = None
        self.error = None
        self.stats = {"connections": 0, "disconnections": 0, "messages_sent": 0, "messages_dropped": 0}

    # -- lifecycle --------------------------------------------------------------------
    def start(self, timeout=10.0):
        self._thread = threading.Thread(target=self._run, name="radar-stream", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            raise RuntimeError("WebSocket server did not start in time")
        if self.error:
            raise RuntimeError(f"WebSocket server failed to start on {self.host}:{self.port}: {self.error}")

    def stop(self):
        if self._loop and self._stop:
            self._loop.call_soon_threadsafe(self._stop.set)
        if self._thread:
            self._thread.join(timeout=5)

    @property
    def client_count(self):
        return len(self._clients)

    # -- publishing (thread-safe) -----------------------------------------------------
    def publish(self, message):
        """Queue a message dict for every connected client. Safe to call from any thread."""
        if message.get("type") == "scan":
            self._latest_scan = message
        loop = self._loop
        if loop is None or loop.is_closed():
            return
        text = json.dumps(message, separators=(",", ":"))
        try:
            loop.call_soon_threadsafe(self._enqueue_all, text)
        except RuntimeError:
            pass  # loop shutting down

    def _enqueue_all(self, text):
        for queue in list(self._clients):
            self._enqueue(queue, text)

    def _enqueue(self, queue, text):
        if queue.full():
            try:
                queue.get_nowait()
                self.stats["messages_dropped"] += 1
            except asyncio.QueueEmpty:
                pass
        queue.put_nowait(text)

    # -- asyncio side -----------------------------------------------------------------
    def _run(self):
        try:
            asyncio.run(self._main())
        except Exception as exc:  # noqa: BLE001 - surfaced through self.error and the log
            self.error = exc
            log.error("WebSocket server stopped: %s", exc)
            self._ready.set()

    async def _main(self):
        from websockets.asyncio.server import serve

        self._loop = asyncio.get_running_loop()
        self._stop = asyncio.Event()
        try:
            server = await serve(self._handler, self.host, self.port, process_request=self._process_request,
                                 ping_interval=5, ping_timeout=10, max_size=64 * 1024, compression=None)
        except OSError as exc:
            self.error = exc
            self._ready.set()
            return
        log.info("WebSocket stream listening on ws://%s:%d/radar (health: http://<board-ip>:%d/health)",
                 self.host, self.port, self.port)
        self._ready.set()
        async with server:
            await self._stop.wait()

    def _process_request(self, connection, request):
        if request.path.startswith("/health"):
            body = dict(self._status_factory())
            body.update({"clients": self.client_count, "stream": self.stats, "time": time.time()})
            response = connection.respond(HTTPStatus.OK, json.dumps(body) + "\n")
            response.headers["Content-Type"] = "application/json"
            return response
        return None

    async def _handler(self, ws):
        peer = ws.remote_address[0] if ws.remote_address else "?"
        queue = asyncio.Queue(maxsize=CLIENT_QUEUE_SIZE)
        self._clients.add(queue)
        self.stats["connections"] += 1
        log.info("PC client connected from %s (clients=%d)", peer, len(self._clients))
        self._enqueue(queue, json.dumps(self._hello_factory(), separators=(",", ":")))
        if self._latest_scan is not None:
            self._enqueue(queue, json.dumps(self._latest_scan, separators=(",", ":")))
        sender = asyncio.create_task(self._sender(ws, queue))
        try:
            async for incoming in ws:  # clients may send {"type":"ping"}; anything else is ignored
                try:
                    if json.loads(incoming).get("type") == "ping":
                        self._enqueue(queue, json.dumps({"type": "pong", "time": time.time()}))
                except (ValueError, AttributeError):
                    pass
        except Exception as exc:  # noqa: BLE001 - connection errors are expected on Wi-Fi
            log.info("PC client %s connection error: %s", peer, exc)
        finally:
            sender.cancel()
            self._clients.discard(queue)
            self.stats["disconnections"] += 1
            log.info("PC client %s disconnected (clients=%d); scanning continues", peer, len(self._clients))

    async def _sender(self, ws, queue):
        try:
            while True:
                text = await queue.get()
                await ws.send(text)
                self.stats["messages_sent"] += 1
        except asyncio.CancelledError:
            pass
        except Exception:  # noqa: BLE001 - the receive loop reports the disconnect
            await ws.close()
