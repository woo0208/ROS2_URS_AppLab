"""외부 PC로 측정 데이터를 보내는 WebSocket 서버 (표준 RFC 6455, JSON 문자 메시지).

별도 스레드에서 따로 돌기 때문에, 네트워크가 느리거나 끊겨도 MCU 데이터 수신은 멈추지 않습니다.
접속한 PC마다 작은 대기열(최대 16개)을 두고, 느린 PC는 가장 오래된 메시지부터 버립니다.
그래서 메모리가 끝없이 늘어나지 않습니다. 새로 접속한 PC는 인사(hello)와 가장 최근 스캔 1개만 받고,
밀린 과거 데이터는 받지 않습니다.

접속 주소:
  ws://<보드IP>:<포트>/radar    측정 데이터 스트림 (경로는 아무거나 허용)
  http://<보드IP>:<포트>/health  상태 확인용 JSON (브라우저나 curl로 열기)
"""

import asyncio
import json
import logging
import threading
import time
from http import HTTPStatus

log = logging.getLogger("radar.stream")

CLIENT_QUEUE_SIZE = 16  # PC 1대당 쌓아 둘 수 있는 최대 메시지 수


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

    # -- 시작 / 종료 --------------------------------------------------------------------
    def start(self, timeout=10.0):
        """서버 스레드를 시작하고, 포트가 열릴 때까지 기다립니다. 실패하면 RuntimeError."""
        self._thread = threading.Thread(target=self._run, name="radar-stream", daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout):
            raise RuntimeError("WebSocket server did not start in time")
        if self.error:
            raise RuntimeError(f"WebSocket server failed to start on {self.host}:{self.port}: {self.error}")

    def stop(self):
        """서버를 멈추고 스레드가 끝나길 최대 5초 기다립니다."""
        if self._loop and self._stop:
            self._loop.call_soon_threadsafe(self._stop.set)
        if self._thread:
            self._thread.join(timeout=5)

    @property
    def client_count(self):
        """지금 접속해 있는 PC 수."""
        return len(self._clients)

    # -- 메시지 보내기 (어느 스레드에서 불러도 안전) -------------------------------------
    def publish(self, message):
        """메시지를 접속한 모든 PC의 대기열에 넣습니다. 어느 스레드에서 불러도 안전합니다.
        스캔 메시지는 "최근 스캔"으로 기억해 두었다가 새로 접속한 PC에게 먼저 보내 줍니다."""
        if message.get("type") == "scan":
            self._latest_scan = message
        loop = self._loop
        if loop is None or loop.is_closed():
            return
        text = json.dumps(message, separators=(",", ":"))
        try:
            loop.call_soon_threadsafe(self._enqueue_all, text)
        except RuntimeError:
            pass  # 서버가 종료되는 중이면 그냥 무시

    def _enqueue_all(self, text):
        for queue in list(self._clients):
            self._enqueue(queue, text)

    def _enqueue(self, queue, text):
        # 대기열이 가득 찼으면 가장 오래된 메시지를 하나 버리고 새 메시지를 넣음
        if queue.full():
            try:
                queue.get_nowait()
                self.stats["messages_dropped"] += 1
            except asyncio.QueueEmpty:
                pass
        queue.put_nowait(text)

    # -- 서버 스레드 안에서 도는 부분 (asyncio) ------------------------------------------
    def _run(self):
        try:
            asyncio.run(self._main())
        except Exception as exc:  # noqa: BLE001 - 오류는 self.error 와 로그로 알림
            self.error = exc
            log.error("WebSocket server stopped: %s", exc)
            self._ready.set()

    async def _main(self):
        # 5초마다 ping으로 연결 상태를 확인, 메시지 최대 64 kB, 압축 사용 안 함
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
        # /health 로 들어온 일반 HTTP 요청에는 상태 JSON으로 답하고, 나머지는 WebSocket 연결로 넘김
        if request.path.startswith("/health"):
            body = dict(self._status_factory())
            body.update({"clients": self.client_count, "stream": self.stats, "time": time.time()})
            response = connection.respond(HTTPStatus.OK, json.dumps(body) + "\n")
            response.headers["Content-Type"] = "application/json"
            return response
        return None

    async def _handler(self, ws):
        # PC 1대가 접속했을 때 실행: 대기열을 만들고 hello + 최근 스캔을 먼저 보낸 뒤, 끊길 때까지 유지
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
            async for incoming in ws:  # PC는 {"type":"ping"} 을 보낼 수 있음(pong으로 답함). 나머지는 무시
                try:
                    if json.loads(incoming).get("type") == "ping":
                        self._enqueue(queue, json.dumps({"type": "pong", "time": time.time()}))
                except (ValueError, AttributeError):
                    pass
        except Exception as exc:  # noqa: BLE001 - Wi-Fi에서는 연결 오류가 흔하므로 로그만 남김
            log.info("PC client %s connection error: %s", peer, exc)
        finally:
            sender.cancel()
            self._clients.discard(queue)
            self.stats["disconnections"] += 1
            log.info("PC client %s disconnected (clients=%d); scanning continues", peer, len(self._clients))

    async def _sender(self, ws, queue):
        # 대기열에서 메시지를 하나씩 꺼내 PC로 보냄
        try:
            while True:
                text = await queue.get()
                await ws.send(text)
                self.stats["messages_sent"] += 1
        except asyncio.CancelledError:
            pass
        except Exception:  # noqa: BLE001 - 연결 끊김은 수신 쪽(_handler)에서 로그로 알림
            await ws.close()
