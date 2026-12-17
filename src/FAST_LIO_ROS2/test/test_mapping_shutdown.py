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
                [sys.argv[1], '--ros-args', '--params-file', sys.argv[2], '-p', 'publish.map_en:=true'],
                stdout=stream, stderr=subprocess.STDOUT, env=env)
            try:
                deadline = time.monotonic() + 10
                while 'Node init finished' not in log.read_text(errors='replace'):
                    if time.monotonic() > deadline or proc.poll() is not None:
                        raise RuntimeError(log.read_text(errors='replace'))
                    time.sleep(.05)
                if signum == signal.SIGINT:
                    # Inspect the running publisher rather than parsing a source file.
                    subprocess.run([sys.executable, '-c', '''
import rclpy,time
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy
rclpy.init()
n=rclpy.create_node('check_display_contract')
deadline=time.monotonic()+5
while time.monotonic()<deadline:
    endpoints=n.get_publishers_info_by_topic('/Laser_map')
    if endpoints:break
    rclpy.spin_once(n,timeout_sec=.05)
assert endpoints
q=endpoints[0].qos_profile
assert q.reliability==ReliabilityPolicy.RELIABLE
assert q.durability==DurabilityPolicy.TRANSIENT_LOCAL
n.destroy_node()
rclpy.shutdown()
'''],env=env,check=True,timeout=10)
                start = time.monotonic()
                proc.send_signal(signum)
                code = proc.wait(timeout=4)
                print(signum.name, code, time.monotonic() - start, flush=True)
                if time.monotonic()-start >= 1.0 or code or 'Rebuild thread terminated normally' not in log.read_text():
                    raise RuntimeError(log.read_text())
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()
