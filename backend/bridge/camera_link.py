"""Virtual A-board camera TCP endpoint for full-SIL and B-board-in-loop runs."""

from __future__ import annotations

import asyncio
import time
from typing import TYPE_CHECKING

from embedded.algo_linux.camera_proto import encode_camera_frame

if TYPE_CHECKING:
    from backend.bridge.a_input_log import AInputRecorder
    from backend.bridge.hil_bridge import FpvFrameBroker


class CameraTcpServer:
    """Expose simulator FPV as the camera stream produced by virtual A-board."""

    def __init__(
        self,
        broker: FpvFrameBroker,
        host: str = "127.0.0.1",
        port: int = 9200,
        recorder: AInputRecorder | None = None,
    ) -> None:
        self.broker = broker
        self.host = host
        self.port = port
        self.recorder = recorder
        self.server: asyncio.AbstractServer | None = None
        self.clients = 0
        self.tx_count = 0
        self._seq = 0
        self._client_tasks: set[asyncio.Task[None]] = set()

    async def start(self) -> int:
        if self.server is not None:
            return self.port
        self.server = await asyncio.start_server(self._handle_client, self.host, self.port)
        sock = self.server.sockets[0] if self.server.sockets else None
        if sock is not None:
            self.port = int(sock.getsockname()[1])
        return self.port

    async def close(self) -> None:
        server = self.server
        if server is not None:
            server.close()
            self.server = None
        current = asyncio.current_task()
        pending = [task for task in self._client_tasks if task is not current]
        for task in pending:
            task.cancel()
        if pending:
            await asyncio.gather(*pending, return_exceptions=True)
        if server is not None:
            await server.wait_closed()

    def status(self) -> dict[str, int | bool]:
        return {
            "enabled": self.server is not None,
            "port": self.port,
            "clients": self.clients,
            "tx_count": self.tx_count,
        }

    async def _handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        del reader
        task = asyncio.current_task()
        if task is not None:
            self._client_tasks.add(task)
        queue = self.broker.subscribe()
        self.clients += 1
        try:
            latest = self.broker.get_latest_delayed()
            if latest:
                await self._send(writer, latest)
            while True:
                jpeg = await queue.get()
                # A-board cameras must see the current scene. If this client fell behind,
                # drop queued stale frames instead of replaying old road images to the planner.
                while not queue.empty():
                    try:
                        jpeg = queue.get_nowait()
                    except asyncio.QueueEmpty:
                        break
                await self._send(writer, jpeg)
        except (ConnectionError, OSError, RuntimeError, asyncio.IncompleteReadError, asyncio.CancelledError):
            # A client may close mid-frame; uvloop can surface that as RuntimeError on write.
            pass
        finally:
            self.broker.unsubscribe(queue)
            self.clients = max(0, self.clients - 1)
            writer.close()
            writer.transport.abort()
            if task is not None:
                self._client_tasks.discard(task)

    async def _send(self, writer: asyncio.StreamWriter, jpeg: bytes) -> None:
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        timestamp_ms = int(time.monotonic() * 1000)
        if self.recorder is not None:
            self.recorder.record_camera(self._seq, timestamp_ms, jpeg)
        writer.write(encode_camera_frame(self._seq, timestamp_ms, jpeg))
        await writer.drain()
        self.tx_count += 1
