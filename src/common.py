import utime

class Task:

    def __init__(self, action, interval_ms=0, run_once=False, name=None, arg=None):
        self.interval_ms = interval_ms
        self.action = action
        self.run_once = run_once
        self.last_run = utime.ticks_ms()
        self.name = name
        self.arg = arg

    def should_run(self):
        # run on every loop cycle
        if self.interval_ms == 0:
            return True
        return utime.ticks_diff(utime.ticks_ms(), self.last_run) >= self.interval_ms

    def run(self):
        if self.arg is not None:
            action_flag = self.action(self.arg)
        else:
            action_flag = self.action()
        self.last_run = utime.ticks_ms()
        return self.run_once or action_flag
