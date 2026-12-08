"""Stops the KC908 transmitter when the server dies while transmitting.

The server keeps our stdin open and writes "ok" after a regular stop. End of file without "ok" means that it died.
"""

import sys
import time

from .device import emergency_stop


def main() -> None:
    if b"ok" in sys.stdin.buffer.read():
        return
    for _ in range(20):
        try:
            emergency_stop(int(sys.argv[1]))
            return
        except Exception:  # noqa: BLE001
            time.sleep(0.5)


if __name__ == "__main__":
    main()
