"""Exercise the existing static Nav2 route suite and one-shot localization, localhost only.

Run from a built, sourced fastlio_minco workspace. Paths: MAP BAG NEW_LOG_DIRECTORY.
"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from contextlib import contextmanager

pcd, bag, output = (Path(p).resolve() for p in sys.argv[1:])
assert pcd.is_file() and bag.is_dir()
output.mkdir(parents=True, exist_ok=False)


@contextmanager
def launch(cmd, log, env):
    with (output/log).open('w') as f:
        p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT,
                             start_new_session=True)
        try:
            yield p
        finally:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGTERM)
                    p.wait(timeout=8)


def wait_for(p, log, needle, seconds):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        if needle in (output/log).read_text(errors='replace'):
            return True
        if p.poll() is not None:
            return False
        time.sleep(.3)
    return False


def environment(domain):
    return dict(os.environ, ROS_DOMAIN_ID=str(domain), STATIC_ROS_DOMAIN_ID=str(domain),
                ROS_LOCALHOST_ONLY='1', MAP_PCD=str(pcd), ROS_LOG_DIR=str(output/'ros'))


env = environment(183)
with launch(['bash', 'launch_nav_chain.sh', '--static', 'use_rviz:=false'], 'static.log', env):
    time.sleep(5)
    with (output/'routes.log').open('w') as f:
        test = subprocess.run([sys.executable, 'src/navigation/test/check_static_routes.py'],
                              env=env, stdout=f, stderr=subprocess.STDOUT, timeout=100)
    print((output/'routes.log').read_text(), flush=True)

env = environment(184)
with launch(['ros2','launch','fast_lio','reloc_mid360.launch.py','use_rviz:=false',
             'start_map:=false','use_sim_time:=true','map_pcd:='+str(pcd)], 'reloc.log', env) as ros:
    time.sleep(4)
    with launch(['ros2','bag','play',str(bag),'--clock','--disable-keyboard-controls',
                 '--rate','0.8'], 'play.log', env):
        success = wait_for(ros,'reloc.log','重定位成功',35)
    for line in (output/'reloc.log').read_text(errors='replace').splitlines():
        if '重定位成功' in line or '读取先验地图' in line:
            print(line)
sys.exit(0 if success and not test.returncode else 1)
