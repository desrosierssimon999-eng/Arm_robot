"""A single asyncio loop thread shared by Flask request handlers."""

import asyncio
from concurrent.futures import TimeoutError as FutureTimeoutError
import threading


class AsyncLoopRunner:
    def __init__(self):
        self._loop = None
        self._thread = None
        self._ready = threading.Event()

    @property
    def is_running(self):
        return self._loop is not None and self._loop.is_running()

    def start(self):
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run,
            name="robot-asyncio",
            daemon=True,
        )
        self._thread.start()
        if not self._ready.wait(timeout=5):
            raise RuntimeError("Robot asyncio loop failed to start")

    def submit(self, coroutine, timeout=None):
        if self._loop is None or not self._loop.is_running():
            coroutine.close()
            raise RuntimeError("Robot asyncio loop is not running")
        future = asyncio.run_coroutine_threadsafe(coroutine, self._loop)
        try:
            return future.result(timeout=timeout)
        except FutureTimeoutError:
            future.cancel()
            raise TimeoutError("Robot command timed out") from None

    def stop(self):
        if self._loop is None or not self._loop.is_running():
            return
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(timeout=5)
        if self._thread.is_alive():
            raise RuntimeError("Robot asyncio loop did not stop cleanly")
        self._loop = None
        self._thread = None
        self._ready.clear()

    def _run(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._loop = loop
        self._ready.set()
        try:
            loop.run_forever()
        finally:
            pending = asyncio.all_tasks(loop)
            for task in pending:
                task.cancel()
            if pending:
                loop.run_until_complete(
                    asyncio.gather(*pending, return_exceptions=True)
                )
            loop.close()
