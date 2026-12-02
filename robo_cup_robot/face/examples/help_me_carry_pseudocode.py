"""Pseudocode ONLY; don't add any unnecessary expression changes."""
def help_me_carry_existing_task(self):
    self.face_task_event('start', 'help_me_carry') # automatically smiles
    try:
        self.run_existing_help_me_carry_logic()    # smiling throughout
        self.finish_all_task_actions_and_speech()
    except Exception:
        self.finish_abort_cleanup()
        self.face_task_event('abort', 'help_me_carry')  # idle when safe
        raise
    else:
        self.face_task_event('complete', 'help_me_carry')  # idle
