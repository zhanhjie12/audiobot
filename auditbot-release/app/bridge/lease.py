"""One operator owns control; spectator tabs cannot sustain its heartbeat."""
import threading


class OperatorLease:
    def __init__(self, timeout=.5):
        self.timeout = timeout
        self.owner, self.last_seen = None, 0.0
        self.max_gap = 0.0
        self.lock = threading.Lock()

    def claim(self, sid, now):
        with self.lock:
            if self.owner not in (None, sid):
                return False
            self.owner, self.last_seen = sid, now
            self.max_gap = 0.0
            return True

    def touch(self, sid, now):
        with self.lock:
            if sid != self.owner or not 0 <= now - self.last_seen <= self.timeout:
                return False
            self.max_gap = max(self.max_gap, now - self.last_seen)
            self.last_seen = now
            return True

    def diagnostics(self, now):
        with self.lock:
            return {"timeout_s": self.timeout, "max_gap_s": round(self.max_gap, 3),
                    "age_s": round(max(0, now-self.last_seen), 3) if self.last_seen else None,
                    "claimed": self.owner is not None}

    def owns(self, sid, now):
        with self.lock:
            return self.owner == sid and 0 <= now - self.last_seen <= self.timeout

    def release(self, sid):
        with self.lock:
            if self.owner != sid:
                return False
            self.owner = None
            return True

    def expire(self, now):
        with self.lock:
            if self.owner is not None and now - self.last_seen > self.timeout:
                self.owner = None
                return True
            return False
