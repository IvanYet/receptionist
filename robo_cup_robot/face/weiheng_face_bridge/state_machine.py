"""Testable face/lifecycle transitions. Does not import ROS or Pygame.

Lifecycle messages provide the only knowledge of task completion. Once an active
 task finishes, smile/normal commands are ignored until a new task starts. This
 prevents a late ASR callback from waking the sleeping face accidentally.
"""
from .protocol import normalize_expression, parse_task_event


class FaceStateMachine:
    def __init__(self, initial='sleep'):
        normalized = normalize_expression(initial)
        if normalized is None:
            raise ValueError('Initial expression must be smile, normal, sleep or idle')
        self.expression = normalized
        self.active_task = None
        self.lifecycle_seen = False

    def on_expression(self, raw):
        """Return (accepted, reason), leaving .expression ready for rendering."""
        selected = normalize_expression(raw)
        if selected is None:
            return False, f'invalid expression: {raw!r}'
        if self.lifecycle_seen and self.active_task is None and selected != 'sleep':
            return False, 'no task active; ignoring late smile/loading command'
        self.expression = selected
        return True, f'expression: {selected}'

    def on_task_event(self, raw):
        event = parse_task_event(raw)
        if event is None:
            return False, f'invalid task event: {raw!r}'
        action, task = event
        if action == 'start':
            self.lifecycle_seen = True
            previous_task = self.active_task
            self.active_task = task
            self.expression = 'smile'
            if previous_task and previous_task != task:
                return True, f'task {task} started; superseded {previous_task}'
            return True, f'task {task} started; face smile'
        if self.active_task != task:
            return False, f'ignored stale {action}:{task}; active={self.active_task!r}'
        self.active_task = None
        self.expression = 'sleep'
        return True, f'task {task} {action}; face sleep (idle)'
