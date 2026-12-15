"""Exercise the real executor and tree thread without touching project logs."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

for signum in (signal.SIGINT, signal.SIGTERM):
    with tempfile.TemporaryDirectory() as directory:
        env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='116',
                   FASTLIO_LOG_DIR=directory, ROS_LOG_DIR=directory)
        log = Path(directory) / 'startup.txt'
        with log.open('w') as stream:
            proc = subprocess.Popen(
                [sys.argv[1], '--ros-args', '--params-file', sys.argv[2]],
                stdout=stream, stderr=subprocess.STDOUT, env=env)
            try:
                deadline = time.monotonic() + 10
                while 'Node init finished' not in log.read_text(errors='replace'):
                    if time.monotonic() > deadline or proc.poll() is not None:
                        raise RuntimeError(log.read_text(errors='replace'))
                    time.sleep(.05)
                start = time.monotonic()
                proc.send_signal(signum)
                code = proc.wait(timeout=4)
                print(signum.name, code, time.monotonic() - start, flush=True)
                if code or 'Rebuild thread terminated normally' not in log.read_text():
                    raise RuntimeError(log.read_text())
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()
