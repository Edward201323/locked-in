import _winapi
import importlib.util
import itertools
import os
import signal
import sys

spec = importlib.util.spec_from_file_location("subprocess", os.path.join(os.path.dirname(os.__file__), "subprocess.py"))
real = importlib.util.module_from_spec(spec)
sys.modules["subprocess"] = real
spec.loader.exec_module(real)

usual_popen = real.Popen
numbers = itertools.count()
priority = int(os.environ.get("SO101_PRIORITY", 0))


class PopenThatCanInterrupt(usual_popen):
    def __init__(self, *args, env=None, **kwargs):
        name = f"so101-python-stop-{os.getpid()}-{next(numbers)}"
        self.stop_event = _winapi.CreateEventW(0, False, False, name)
        super().__init__(*args, env={**(os.environ if env is None else env), "SO101_STOP_EVENT": name}, **{"creationflags": priority, **kwargs})

    def send_signal(self, number):
        if number == signal.SIGINT: _winapi.SetEvent(self.stop_event)
        else: super().send_signal(number)


real.Popen = PopenThatCanInterrupt
