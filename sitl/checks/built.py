"""S1: the ArduRover SITL binary exists in the guest and runs: boot it on ArduPilot's built-in rover physics (no CARLA, own
instance/ports), read the firmware version over MAVLink (STATUSTEXT banner), and check it is the Rover release tag checked out."""
import re, sys
from common import guest, finish

PROBE = r'''
import os, subprocess, tempfile, time
from pymavlink import mavutil
AP = os.path.expanduser("~/ardu-sim/ardupilot")
print("TAG", subprocess.run(["git", "-C", AP, "describe", "--tags", "--exact-match", "--match", "Rover-*"], capture_output=True, text=True).stdout.strip())
d = tempfile.mkdtemp()
p = subprocess.Popen([AP + "/build/sitl/bin/ardurover", "--model", "rover", "-w", "-I7", "--speedup", "5",
                      "--defaults", AP + "/Tools/autotest/default_params/rover.parm"], cwd=d, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
try:
    m = None
    for _ in range(40):
        try: m = mavutil.mavlink_connection("tcp:127.0.0.1:5830", retries=0); break
        except Exception: time.sleep(0.5)
    t0 = time.time(); m.mav.request_data_stream_send(1, 1, 0, 1, 1) if m else None
    while m and time.time() - t0 < 60:
        x = m.recv_match(type=["STATUSTEXT", "HEARTBEAT"], blocking=True, timeout=2)
        if x is not None and x.get_type() == "STATUSTEXT" and "ArduRover" in x.text: print("VERSION", x.text); break
        if x is not None and x.get_type() == "HEARTBEAT" and time.time() - t0 > 3:
            m.mav.command_long_send(1, 1, 42428, 0, 0, 0, 0, 0, 0, 0, 0)  # MAV_CMD_DO_SEND_BANNER -> "ArduRover Vx.y.z (hash)"
finally:
    p.terminate(); p.wait(10)
'''
p = guest("pkill -f 'ardurove[r] --model rover' ; ~/carla-env/bin/python -", 180, PROBE)
out = p.stdout; print(out.strip())
tag = re.search(r"^TAG (Rover-\S+)", out, re.M); ver = re.search(r"^VERSION (ArduRover V(\d+\.\d+\.\d+)\S*)", out, re.M)
fails = []
if not tag: fails.append("ardupilot checkout is not on a Rover release tag")
if not ver: fails.append("binary did not report an ArduRover version over MAVLink:\n" + p.stderr[-1500:])
if tag and ver and tag.group(1) != "Rover-" + ver.group(2): fails.append("version %s does not match tag %s" % (ver.group(1), tag.group(1)))
finish("ROVER BUILT", fails)
