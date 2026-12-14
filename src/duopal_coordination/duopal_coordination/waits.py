"""Waits with timeouts in simulated time, and wall-clock limits that end them when the simulation
is paused or /clock stops."""
import time

# Wall seconds without a new /clock value after which a wait gives up.
STALL_LIMIT = 300.0
# Longest wall-clock duration of a wait: WALL_FACTOR * timeout + WALL_MARGIN.
WALL_FACTOR, WALL_MARGIN = 100.0, 300.0


class Deadline:
    """A timeout of simulated seconds from now; now() reads the node's clock."""

    def __init__(self, now, timeout):
        self.now, self.timeout = now, timeout
        self.last = now()
        # A clock that has not arrived yet reads 0: the timeout starts with its first value.
        self.start = self.last or None
        self.changed = time.monotonic()
        self.end = self.changed + WALL_FACTOR * timeout + WALL_MARGIN
        self.reason = ''

    def expired(self):
        t, wall = self.now(), time.monotonic()
        if t != self.last:
            self.last, self.changed = t, wall
            self.start = self.start or t
        if self.start is not None and t - self.start > self.timeout:
            self.reason = f'{self.timeout:g} s simulated'
        elif wall - self.changed > STALL_LIMIT:
            self.reason = f'wall-clock safety limit: /clock stopped for {STALL_LIMIT:.0f} s'
        elif wall > self.end:
            self.reason = f'wall-clock safety limit of {WALL_FACTOR * self.timeout + WALL_MARGIN:.0f} s'
        return bool(self.reason)

    def on_safety_limit(self):
        return self.reason.startswith('wall-clock')


class SimWaits:
    """sleep, wait_for and call of a node, in simulated time. The node provides now();
    check_break() is called while sleeping and waiting and may raise."""

    def check_break(self):
        pass

    def sleep(self, dt):
        deadline = Deadline(self.now, dt)
        while not deadline.expired():
            self.check_break()
            time.sleep(0.005)
        if deadline.on_safety_limit():
            raise RuntimeError(f'sleep of {dt:g} s ended by the {deadline.reason}')

    def wait_for(self, cond, timeout, what=None):
        deadline = Deadline(self.now, timeout)
        while not cond() and not deadline.expired():
            self.check_break()
            time.sleep(0.02)
        ok = cond()
        if not ok and what:
            raise RuntimeError(f'timeout waiting for {what} ({deadline.reason})')
        return ok

    def call(self, client, request, timeout=30.0):
        """A service call; it also works while the node is stopping, so without check_break()."""
        deadline = Deadline(self.now, timeout)
        while not client.service_is_ready():
            if deadline.expired():
                raise RuntimeError(f'service {client.srv_name} unavailable ({deadline.reason})')
            time.sleep(0.05)
        deadline = Deadline(self.now, timeout)
        future = client.call_async(request)
        while not future.done():
            if deadline.expired():
                raise RuntimeError(f'service {client.srv_name} timed out ({deadline.reason})')
            time.sleep(0.01)
        return future.result()
