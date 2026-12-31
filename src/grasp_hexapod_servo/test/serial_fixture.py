"""Packet emulator using only a newly allocated Linux PTY pair."""
import os
import pty
import select
import threading


class Bus:
    def __init__(self):
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        self.positions = {99: 683}
        self.writes = []
        self.errors = []
        self.drop_feedback = False
        self.stopped = threading.Event()
        self.worker = threading.Thread(target=self.run, daemon=True)

    def close(self):
        self.stopped.set()
        self.worker.join(timeout=1)
        os.close(self.master)
        os.close(self.slave)

    def run(self):
        buf = bytearray()
        while not self.stopped.is_set():
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            buf.extend(os.read(self.master, 256))
            while len(buf) >= 4 and len(buf) >= buf[3] + 3:
                end = buf[3] + 3
                frame = buf[:end]
                del buf[:end]
                if frame[:2] != b'\x55\x55' or sum(frame[2:]) % 256 != 255:
                    self.errors.append(frame)
                    continue
                sid, command = frame[2], frame[4]
                if command == 28 and len(frame) == 6:
                    if self.drop_feedback:
                        continue
                    pulse = self.positions.get(sid, 500)
                    body = bytes((sid, 5, 28, pulse & 255, pulse >> 8))
                    os.write(self.master, b'\x55\x55' + body + bytes((255 - sum(body) % 256,)))
                elif command == 1 and len(frame) == 10:
                    self.positions[sid] = int.from_bytes(frame[5:7], 'little')
                    self.writes.append((sid, command, bytes(frame[5:9])))
                elif command == 31 and len(frame) == 7:
                    self.writes.append((sid, command, bytes(frame[5:6])))
                else:
                    self.errors.append(frame)
