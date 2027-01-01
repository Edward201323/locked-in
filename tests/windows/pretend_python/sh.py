import subprocess
import sys
import time

shell = subprocess.Popen(["C:/Program Files/Git/usr/bin/sh.exe", *(word.replace("\\", "/") for word in sys.argv[1:])])
try:
    while shell.poll() is None: time.sleep(0.005)
    sys.exit(shell.returncode)
except KeyboardInterrupt:
    subprocess.run(["taskkill", "/F", "/T", "/PID", str(shell.pid)], capture_output=True)
    sys.exit(0)
