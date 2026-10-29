"""Records steps of CLOCK_REALTIME against CLOCK_MONOTONIC (WSL2 host time sync). ROS log stamps use the realtime
clock, so a step makes log-time intervals wrong. Prints one line per step larger than 50 ms.
  python3 results/task8/clock_monitor.py <seconds> >> results/task8/clock_steps.log
"""
import sys
import time

end = time.monotonic() + float(sys.argv[1])
prev = time.time() - time.monotonic()
print('start %.3f offset %.6f' % (time.time(), prev), flush=True)
while time.monotonic() < end:
    time.sleep(0.2)
    off = time.time() - time.monotonic()
    if abs(off - prev) > 0.05:
        print('step at realtime %.3f: %+.3f s' % (time.time(), off - prev), flush=True)
    prev = off
print('end %.3f offset %.6f' % (time.time(), prev), flush=True)
