#!/usr/bin/env python3
"""Starts the EB500 simulator, runs test_device.py against it, stops the simulator."""
import os
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = 15555

sim = subprocess.Popen([sys.executable, os.path.join(HERE, "..", "tools", "eb500_sim.py"), "--port", str(PORT)])
try:
    for _ in range(50):  # wait until the SCPI port accepts connections
        try:
            socket.create_connection(("127.0.0.1", PORT), timeout=0.2).close()
            break
        except OSError:
            time.sleep(0.1)
    rc = subprocess.call([sys.executable, os.path.join(HERE, "test_device.py"),
                          "--addr", "127.0.0.1", "--port", str(PORT), "--sim"])
finally:
    sim.terminate()
    sim.wait()
sys.exit(rc)
