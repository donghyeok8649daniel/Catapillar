"""High-resolution monotonic host clock, shared by all owned worker processes.

perf_counter is monotonic and system-wide on supported Python 3.10+ platforms.
Use one clock domain for captures, HTTP receipts, leases and the control loop.
"""
import time


def monotonic():
    return time.perf_counter()
