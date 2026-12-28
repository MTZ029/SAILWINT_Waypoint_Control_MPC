"""QGC-specific simulation command compatibility, isolated from strict transport tests."""
from dataclasses import replace
from advanced_mavlink_commands import AdvancedMAVLinkCommands
from advanced_command_protocol import Decision, Operation
from advanced_command_manager import CommandResult, Outcome

class QGCRuntimeCommands(AdvancedMAVLinkCommands):
    selected_mode = 4
    mode_generation = None

    def reported_mode(self):
        c=self.coordinator
        if c.status == 'RUNNING': return 10
        if c.status == 'READY' and self.mode_generation == c.generation: return self.selected_mode
        return 4

    def handle_message(self, message):
        if message.get_type() != 'COMMAND_LONG':
            return super().handle_message(message)
        M=self.constants
        decoded=self.decoder.decode(message)
        if decoded.decision == Decision.IGNORED:
            return super().handle_message(message)
        # QGC uses 255 for initial commands. Keep ordinary retry rules intact.
        if decoded.confirmation == 255:
            decoded=replace(decoded, confirmation=0)
        c=self.coordinator
        if message.command == M.MAV_CMD_DO_SET_MODE:
            custom=message.param2
            guided=(custom==15 and message.param1==1 and decoded.decision==Decision.UNSUPPORTED and decoded.reason=='Unsupported advanced mode')
            if (guided or (decoded.decision==Decision.VALID and custom in (4,10))) and c.ready:
                self.manager.synchronize()
                if self.faulted or self.pending_count or self.receiver.receiving or (self.armed and not self.manager._authorized(decoded)):
                    result=CommandResult(decoded,Outcome.DENIED,c.generation,'Mode selection unavailable')
                elif custom==10 and self.armed:
                    result=self.manager.handle(replace(decoded,operation=Operation.START))
                else:
                    self.selected_mode=int(custom); self.mode_generation=c.generation
                    result=CommandResult(decoded,Outcome.ACCEPTED,c.generation,'Ready mode selected; no movement')
                self.messages+=1; self._emit(result); return True
        if decoded.confirmation==0 and message.confirmation==255:
            self.messages+=1
            if decoded.operation==Operation.ABORT and not self.enable_termination:
                result=CommandResult(decoded,Outcome.UNSUPPORTED,c.generation,'Termination mapping not enabled')
            else:
                result=self.manager.handle(decoded)
            self._emit(result); return True
        return super().handle_message(message)
