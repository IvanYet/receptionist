import sys
sys.path.insert(0, "/home/hao/Desktop/receptionist")
import robo_cup_robot.task_manager.test_flow_sim as sim
task = sim.task
task._FACE = lambda expression=None, event=None: sim.LOG.append(f"FACE {event or expression}")
ok = True
def check(label, cond):
    global ok
    ok &= bool(cond); print(("PASS " if cond else "FAIL ") + label)

log = sim.run("face: normal run", sim.HAPPY)
faces = [l for l in log if l.startswith("FACE")]
check("first face event is start:receptionist (before any speech)", log[0] == "FACE start:receptionist")
check("last line overall is complete:receptionist (after final introduction speech)",
      log[-1] == "FACE complete:receptionist" and any(l.startswith('SAY') for l in log[:-1]))
heard = [i for i, l in enumerate(log) if l.startswith("  guest:")]
check(f"each of {len(heard)} transcripts: normal right before, smile right after",
      all(log[i-1] == "FACE normal" and log[i+1] == "FACE smile" for i in heard))
check("no extra/other face events", set(faces) == {"FACE start:receptionist", "FACE normal", "FACE smile", "FACE complete:receptionist"}
      and faces.count("FACE complete:receptionist") == 1 and faces.count("FACE start:receptionist") == 1)
check("normal only during transcription (count matches)", faces.count("FACE normal") == len(heard))

# Transcription error -> smile before retry
class BadOnce(sim.FakeScribe):
    def __init__(s, a): super().__init__(a); s.n = 0
    def listen(s, f):
        s.n += 1
        if s.n == 1: raise RuntimeError("whisper died")
        return super().listen(f)
sim.LOG.clear()
ids = iter(["guest_1", "guest_2"]); task.next_guest_id = lambda: next(ids)
task.run_receptionist1(sim.FakeRecorder(), BadOnce(sim.HAPPY), sim.FakeMouth(), sim.FakeMonitor())
log = list(sim.LOG)
i = log.index("FACE normal")
check("STT error: normal then smile before the retry question", log[i+1] == "FACE smile" and log[i+2].startswith("SAY"))
check("STT error is not a task failure; still completes", log[-1] == "FACE complete:receptionist" and not any("fail:" in l for l in log))

# Nav not ready -> fail after the spoken message
class NoNav(sim.FakeMonitor):
    def wait_for_navigation(self, timeout=0): return False
sim.LOG.clear()
task.run_receptionist1(sim.FakeRecorder(), sim.FakeScribe([]), sim.FakeMouth(), NoNav())
log = list(sim.LOG)
check("nav not ready: start, spoken message, then fail:receptionist",
      log[0] == "FACE start:receptionist" and log[-1] == "FACE fail:receptionist" and log[-2].startswith("SAY"))
check("task-active flag cleared after terminal events", task._FACE_TASK_ACTIVE is False)
print("ALL OK" if ok else "SOME FAILED")
