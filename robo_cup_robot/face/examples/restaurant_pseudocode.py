"""Pseudocode ONLY. Switch to normal just BEFORE listening begins."""
def restaurant_existing_task(self):
    self.face_task_event('start', 'restaurant')
    try:
        while self.more_customers_to_serve():
            self.ask_for_order()
            self.set_face('normal')
            try:
                order = self.record_and_transcribe_order()
            finally:
                self.set_face('smile')  # final STT or error; before confirmation
            self.confirm_order(order)
        self.complete_all_restaurant_actions_and_final_speech()
    except Exception:
        self.finish_abort_cleanup()
        self.face_task_event('abort', 'restaurant')
        raise
    else:
        self.face_task_event('complete', 'restaurant')
