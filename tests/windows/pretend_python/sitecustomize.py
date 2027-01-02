# Tests give a script one second to start and play, so this imports nothing that takes long.
import _thread
import _winapi
import msvcrt
import os
import select
import time

MAY_WAIT_FOR_IT = 0x00100000


def has_input(pipe) -> bool:
    try: return _winapi.PeekNamedPipe(msvcrt.get_osfhandle(pipe if isinstance(pipe, int) else pipe.fileno()), 0)[0] > 0
    except OSError: return True


usual_select = select.select


def select_with_pipes(read, write, other, timeout=None):
    if not read or any(hasattr(file, "getsockname") for file in read):
        return usual_select(read, write, other, timeout)
    until = None if timeout is None else time.monotonic() + timeout
    while True:
        ready = [file for file in read if has_input(file)]
        if ready or (until is not None and time.monotonic() >= until):
            return ready, [], []
        time.sleep(0.001)


select.select = select_with_pipes


def stop_when_told(event) -> None:
    import _signal
    while True:
        _winapi.WaitForSingleObject(event, _winapi.INFINITE)
        _signal.raise_signal(_signal.SIGINT)


told_by = os.environ.pop("SO101_STOP_EVENT", None)
event = told_by and _winapi.OpenEventW(MAY_WAIT_FOR_IT, False, told_by)
if event: _thread.start_new_thread(stop_when_told, (event,))
