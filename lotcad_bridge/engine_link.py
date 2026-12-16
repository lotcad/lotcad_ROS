"""LotCAD 외부 연결(link) — TCP, 줄 하나 = JSON 하나. 보내기, 답(id) 기다리기, 끊기면 다시 붙기. ROS 를 모른다."""
import json
import socket
import threading
import time


class EngineLink:
    """엔진 TCP 연결 — 보내기, 답(id) 기다리기, 끊기면 다시 붙기."""

    def __init__(self, host, port, log):
        self.host, self.port, self.log = host, port, log
        self.sock = None
        self.lock = threading.Lock()
        self.replies = {}
        self.reply_cv = threading.Condition()
        self.next_id = 1
        self.generation = 0          # 다시 붙을 때마다 +1 — 노드가 로봇을 다시 싣는다

    def connected(self):
        return self.sock is not None

    def connect(self):
        try:
            s = socket.create_connection((self.host, self.port), timeout=2.0)
        except OSError:
            return False
        s.settimeout(None)
        with self.lock:
            self.sock = s
            self.generation += 1
        threading.Thread(target=self._reader, args=(s,), daemon=True).start()
        self.log(f"엔진에 붙음 {self.host}:{self.port}")
        return True

    def _drop(self, s):
        with self.lock:
            if self.sock is s:
                self.sock = None
        try:
            s.close()
        except OSError:
            pass

    def _reader(self, s):
        buf = b""
        while True:
            try:
                chunk = s.recv(65536)
            except OSError:
                chunk = b""
            if not chunk:
                self._drop(s)
                self.log("엔진 연결 끊김 — 다시 붙기를 기다림")
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try:
                    msg = json.loads(line.decode("utf-8"))
                except ValueError:
                    continue
                if isinstance(msg, dict) and msg.get("type") == "result" and "id" in msg:
                    with self.reply_cv:
                        self.replies[msg["id"]] = msg
                        self.reply_cv.notify_all()

    def send(self, obj):
        data = (json.dumps(obj, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")
        with self.lock:
            s = self.sock
        if s is None:
            return False
        try:
            s.sendall(data)
            return True
        except OSError:
            self._drop(s)
            return False

    def call(self, obj, timeout=10.0):
        with self.reply_cv:
            rid = self.next_id
            self.next_id += 1
        obj = dict(obj, id=rid)
        if not self.send(obj):
            return None
        end = time.time() + timeout
        with self.reply_cv:
            while rid not in self.replies:
                left = end - time.time()
                if left <= 0:
                    return None
                self.reply_cv.wait(left)
            return self.replies.pop(rid)
