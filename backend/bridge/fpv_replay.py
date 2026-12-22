"""Headless FPV replay source for B-board-in-loop and regression runs."""

from __future__ import annotations

import asyncio
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from backend.bridge.hil_bridge import FpvFrameBroker


def extract_jpeg_frames(buffer: bytearray) -> list[bytes]:
    """Extract concatenated JPEG images from an image2pipe byte buffer."""
    frames: list[bytes] = []
    while True:
        start = buffer.find(b"\xff\xd8")
        if start < 0:
            if len(buffer) > 1:
                del buffer[:-1]
            break
        end = buffer.find(b"\xff\xd9", start + 2)
        if end < 0:
            if start > 0:
                del buffer[:start]
            break
        end += 2
        frames.append(bytes(buffer[start:end]))
        del buffer[:end]
    return frames


class FpvReplaySource:
    """Decode a video with ffmpeg and publish JPEG frames to FpvFrameBroker."""

    def __init__(
        self,
        broker: FpvFrameBroker,
        path: str | Path,
        *,
        video_filter: str = "crop=640:480:780:145,scale=720:540",
        loop: bool = True,
    ) -> None:
        self.broker = broker
        self.path = str(path)
        self.video_filter = video_filter
        self.loop = loop
        self.process: asyncio.subprocess.Process | None = None
        self.task: asyncio.Task[None] | None = None
        self.frame_count = 0
        self.error: str | None = None

    async def start(self) -> None:
        if self.task is not None:
            return
        if not Path(self.path).is_file():
            raise FileNotFoundError(self.path)
        args = ["ffmpeg", "-hide_banner", "-loglevel", "error"]
        if self.loop:
            args.extend(["-stream_loop", "-1"])
        args.extend(
            [
                "-re",
                "-i",
                self.path,
                "-an",
                "-vf",
                self.video_filter,
                "-f",
                "image2pipe",
                "-vcodec",
                "mjpeg",
                "-q:v",
                "5",
                "pipe:1",
            ]
        )
        self.process = await asyncio.create_subprocess_exec(
            *args,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.DEVNULL,
        )
        self.task = asyncio.create_task(self._run())

    async def stop(self) -> None:
        task = self.task
        process = self.process
        self.task = None
        self.process = None
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        if process is not None:
            if process.returncode is None:
                process.terminate()
            try:
                await asyncio.wait_for(process.wait(), timeout=1.0)
            except asyncio.TimeoutError:
                process.kill()
                await process.wait()

    def status(self) -> dict[str, object]:
        return {
            "enabled": self.task is not None,
            "path": self.path,
            "frame_count": self.frame_count,
            "error": self.error,
        }

    async def _run(self) -> None:
        if self.process is None or self.process.stdout is None:
            return
        buffer = bytearray()
        try:
            while True:
                chunk = await self.process.stdout.read(64 * 1024)
                if not chunk:
                    break
                buffer.extend(chunk)
                for jpeg in extract_jpeg_frames(buffer):
                    self.broker.push_frame(jpeg)
                    self.frame_count += 1
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            self.error = str(exc)
