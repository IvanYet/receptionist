"""Pseudocode ONLY: Claude must hook the existing async/sync callbacks."""

def receptionist_existing_task(self):
    self.face_task_event('start', 'receptionist')
    try:
        # for each field: guest_name, favourite_drink
        for field in ('guest_name', 'favourite_drink'):
            self.ask_guest(field)                 # face smiles while asking
            audio = self.record_guest_answer()   # remains smiling during capture
            self.set_face('normal')              # audio capture finished; STT starting
            try:
                answer = self.transcribe(audio)
            finally:
                self.set_face('smile')           # also on STT timeout/failure
            self.confirm_answer(field, answer)  # face smiles during confirmation
        self.finish_receptionist_task()          # must include final TTS/actions
    except Exception:
        self.finish_abort_cleanup()              # include all required final safe actions
        self.face_task_event('abort', 'receptionist')
        raise
    else:
        self.face_task_event('complete', 'receptionist')
