"""Shared asyncio entry point of the offline servers (mock_radar_server, replay_radar_server).

Ctrl-C in a terminal sends SIGINT to the whole process group and `ros2 launch` forwards another
one, so a second KeyboardInterrupt used to hit the interpreter mid-cleanup (exit code -2). Here
SIGINT/SIGTERM only set an event: the server is stopped once, connections are closed, exit code 0.
"""

import asyncio
import signal


def run_until_signal(make_main):
    """Run the coroutine returned by `make_main()` until it finishes or SIGINT/SIGTERM arrives."""

    async def runner():
        loop = asyncio.get_running_loop()
        stop = asyncio.Event()
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, stop.set)
        task = asyncio.ensure_future(make_main())
        waiter = asyncio.ensure_future(stop.wait())
        await asyncio.wait({task, waiter}, return_when=asyncio.FIRST_COMPLETED)
        for sig in (signal.SIGINT, signal.SIGTERM):
            # Shutting down: a second (forwarded) signal must not abort the clean exit. Cleanup is
            # bounded by the servers' close_timeout; launch can still escalate to SIGKILL.
            loop.remove_signal_handler(sig)
            signal.signal(sig, signal.SIG_IGN)
        waiter.cancel()
        if not task.done():
            task.cancel()
        try:
            await task  # errors such as "address already in use" still propagate
        except asyncio.CancelledError:
            pass

    try:
        asyncio.run(runner())
    except KeyboardInterrupt:  # SIGINT before the handlers were installed
        pass
