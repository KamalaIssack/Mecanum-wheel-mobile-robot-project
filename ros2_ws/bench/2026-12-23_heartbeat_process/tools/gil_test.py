"""HB3 test: does publish() stop the other threads of the same program?

A side thread ticks every 5 ms, like a small heartbeat. The main thread
makes one long call at a time. The longest gap between two ticks shows
whether the side thread kept running during that call.

No robot and no Nucleo needed.
"""
import array
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import UInt8MultiArray

TICK = 0.005
SIZE_MB = 200  # large on purpose, so that one publish() takes a long time
REPEATS = 5

ticks = []
running = True


def side_thread():
    """Write down the time every 5 ms."""
    while running:
        ticks.append(time.monotonic())
        time.sleep(TICK)


def measure(name, call):
    """Run one long call; print its length and the side thread's longest gap."""
    time.sleep(0.2)
    start = time.monotonic()
    call()
    end = time.monotonic()
    time.sleep(0.2)
    # One tick before the call to one tick after it.
    seen = [t for t in list(ticks) if start - 0.05 < t < end + 0.05]
    gap = max(b - a for a, b in zip(seen, seen[1:]))
    print('%-10s took %4.0f ms, side thread: longest gap %4.0f ms'
          % (name, (end - start) * 1000, gap * 1000), flush=True)
    return end - start, gap


def main():
    """Compare time.sleep(), which lets other threads run, with publish()."""
    global running
    rclpy.init()
    node = Node('gil_test')
    pub = node.create_publisher(UInt8MultiArray, 'gil_test', QoSProfile(depth=1))
    msg = UInt8MultiArray()
    msg.data = array.array('B', bytes(SIZE_MB * 1024 * 1024))

    thread = threading.Thread(target=side_thread)
    thread.start()
    try:
        for _ in range(REPEATS):
            measure('sleep', lambda: time.sleep(0.3))
        results = [measure('publish', lambda: pub.publish(msg))
                   for _ in range(REPEATS)]
    finally:
        running = False
        thread.join()
        node.destroy_node()
        rclpy.shutdown()

    if min(took for took, _ in results) < 0.05:
        print('RESULT: unclear, publish() was too short to judge')
    elif all(gap > 0.8 * took for took, gap in results):
        print('RESULT: publish() FREEZES the side thread')
    elif all(gap < 0.3 * took for took, gap in results):
        print('RESULT: the side thread KEEPS RUNNING during publish()')
    else:
        print('RESULT: unclear, send me the numbers')


if __name__ == '__main__':
    main()
