"""Integration illustration only; paste methods into EXISTING ROS 2 task Node.

Do NOT run this file as a standalone ROS 2 node. Caller must publish task start
and task completion at real code boundaries; do not use timers.
"""
from std_msgs.msg import String

# In existing Node.__init__ (create publishers ONCE):
# self.face_expression_pub = self.create_publisher(String, '/robot/face/expression', 10)
# self.face_event_pub = self.create_publisher(String, '/robot/face/task_event', 10)

def set_face(self, expression: str):
    """Call at ASR phase transitions. Expressions: smile, normal, sleep."""
    self.face_expression_pub.publish(String(data=expression))

def face_task_event(self, action: str, task: str):
    """Call after final speech/motion completes for complete or abort."""
    self.face_event_pub.publish(String(data=f'{action}:{task}'))

# Task entry:       self.face_task_event('start', 'receptionist')      --> smile
# After audio ends: self.set_face('normal')                          --> spinner
# STT final:        self.set_face('smile')                           --> smile
# Final TTS done:   self.face_task_event('complete', 'receptionist') --> sleep/idle
# Abort cleanup:   self.face_task_event('abort', 'receptionist')    --> sleep/idle
