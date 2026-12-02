"""Dependency-free protocol. Both publishers send std_msgs/msg/String."""
FACE_TOPIC = '/robot/face/expression'
TASK_EVENT_TOPIC = '/robot/face/task_event'
EXPRESSIONS = ('smile', 'normal', 'sleep')
TASKS = ('receptionist', 'help_me_carry', 'restaurant')
TASK_ACTIONS = ('start', 'complete', 'abort', 'cancel', 'fail')
ALIASES = {
    'happy': 'smile', 'smiling': 'smile', 'awake': 'smile',
    'loading': 'normal', 'thinking': 'normal', 'processing': 'normal',
    'listening': 'normal', 'neutral': 'normal',
    'idle': 'sleep', 'asleep': 'sleep', 'sleeping': 'sleep',
}

def normalize_expression(value):
    if not isinstance(value, str):
        return None
    value = value.strip().lower()
    value = ALIASES.get(value, value)
    return value if value in EXPRESSIONS else None

def parse_task_event(value):
    """Return (action, task) for e.g. 'complete:receptionist' or None."""
    if not isinstance(value, str):
        return None
    parts = value.strip().lower().split(':')
    if len(parts) != 2:
        return None
    action, task = (s.strip() for s in parts)
    if action not in TASK_ACTIONS or task not in TASKS:
        return None
    return action, task
