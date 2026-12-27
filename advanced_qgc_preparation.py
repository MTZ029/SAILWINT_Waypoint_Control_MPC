"""Nonblocking preparation coordinator. One caller owns dispatcher and coordinator."""
from advanced_qgc_mission_bridge import UploadedMission

class PreparationCoordinator:
    def __init__(self, dispatcher):
        self.dispatcher = dispatcher
        self.upload = None
        self.status = 'IDLE'
        self.error = None

    def begin(self, upload):
        if not isinstance(upload, UploadedMission):
            raise TypeError('Expected UploadedMission')
        if self.status != 'IDLE' or self.dispatcher.busy or self.dispatcher.get_state()['status'] != 'IDLE':
            raise RuntimeError('Preparation requires idle dispatcher')
        self.dispatcher.submit('prepare', upload.config)
        self.upload = upload
        self.status = 'PREPARING'

    def tick(self):
        """Never wait for futures. Call periodically from communication thread."""
        if self.status != 'PREPARING':
            return self.status
        result = self.dispatcher.collect()
        if result is not None:
            name, value, error = result
            if name not in ('prepare', 'poll') or error is not None:
                self.status = 'FAILED'
                self.error = error or 'Unexpected dispatcher operation'
                return self.status
            state = self.dispatcher.get_state()
            status = state['status']
            if status in ('READY', 'FAILED'):
                self.status = status
                self.error = state.get('reason') if status == 'FAILED' else None
                return self.status
            if status != 'PREPARING':
                self.status, self.error = 'FAILED', 'Unexpected state: ' + status
                return self.status
        if not self.dispatcher.busy:
            self.dispatcher.submit('poll')
        return self.status
