"""Progress checks for a supervised decrease of the elbow register."""

class ElbowReturnGuard:
    def __init__(self, goal_id, origin, target, duration_ms, submitted):
        self.goal_id = goal_id
        self.origin = origin
        self.target = target
        self.submitted = submitted
        self.startup_limit = min(3.6, duration_ms / 1000 + 0.4)
        self.written = None
        self.write_header_ns = None
        self.last_read_ns = 0
        self.progress = 0
        self.progress_at = None

    def observe(self, now, msg):
        if msg.goal_id != self.goal_id or not msg.command_written or msg.target_raw != self.target:
            return
        if msg.backend != 'real' or not msg.feedback_valid or msg.error:
            return
        if self.written is None:
            self.written = now
            self.write_header_ns = msg.published_at.sec * 10**9 + msg.published_at.nanosec
        read_ns = msg.received_at.sec * 10**9 + msg.received_at.nanosec
        if read_ns < self.write_header_ns or read_ns <= self.last_read_ns:
            return
        self.last_read_ns = read_ns
        delta = self.origin - msg.position_raw
        if delta >= self.progress + 3:
            self.progress = delta
            self.progress_at = now

    def check(self, now, raw):
        if self.written is None:
            if now - self.submitted > 1.3:
                raise RuntimeError('No matching board write confirmation')
        elif self.progress_at is None:
            if now - self.written > self.startup_limit:
                raise RuntimeError('Elbow did not start returning after confirmed write')
        elif abs(raw - self.target) > 5 and now - self.progress_at > 1.3:
            raise RuntimeError('Elbow return stopped progressing after startup')
