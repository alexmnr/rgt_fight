"""Monotonic transport shared by editor and standalone playback."""
from .animation import number


class Transport:
    def __init__(self, animation, now):
        self.animation = animation
        self.playhead = 0.0
        self.speed = 1.0
        self.playing = False
        self.ready = False
        self.error = 'Waiting for mock controllers and scene'
        self.pose = animation.evaluate(0)
        self._anchor_time = now
        self._anchor_head = 0.0
        self._prime = False

    def tick(self, now):
        if self.playing:
            if self._prime:
                # Publish the exact first/seek pose for one command cycle first.
                self._anchor_time, self._anchor_head = now, self.playhead
                self._prime = False
            self.playhead = min(self.animation.duration,
                                self._anchor_head + (now - self._anchor_time) * self.speed)
            self.pose = self.animation.evaluate(self.playhead)
            if self.playhead >= self.animation.duration:
                self.playing = False
        return self.pose

    def readiness(self, ready, error, now):
        if not ready and self.playing:
            self.pause(now)
        self.ready = ready
        self.error = error

    def pause(self, now):
        self.tick(now)
        self.playing = False

    def command(self, command, value, now):
        if command == 'pause':
            self.pause(now)
        elif command == 'play':
            if not self.ready:
                raise ValueError(self.error or 'Mock scene is not ready')
            if self.playhead >= self.animation.duration:
                self.playhead = 0.0
            self.pose = self.animation.evaluate(self.playhead)
            self._anchor_time, self._anchor_head = now, self.playhead
            self._prime = True
            self.playing = self.animation.duration > 0
        elif command in ('seek', 'reset'):
            t = 0.0 if command == 'reset' else number(value, 'Seek time')
            if not 0 <= t <= self.animation.duration:
                raise ValueError('Seek time outside animation')
            self.playhead, self.playing = t, False
            self.pose = self.animation.evaluate(t)
        elif command == 'speed':
            speed = number(value, 'Speed')
            if speed <= 0:
                raise ValueError('Speed must be positive')
            self.tick(now)
            self.speed = speed
            self._anchor_time, self._anchor_head = now, self.playhead
        else:
            raise ValueError(f'Unknown transport command: {command}')

    def preview(self, pose, now):
        self.pause(now)
        self.pose = dict(pose)

    def replace(self, animation, now):
        self.pause(now)
        self.animation = animation
        self.playhead = 0.0
        self.pose = animation.evaluate(0)
