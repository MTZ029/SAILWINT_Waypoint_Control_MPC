
"""Simulation-only scheduled wind experiment.

SAILWINT Chapter 17.8.2C.3D.4

Applies a causal wind-field change on the
navigation thread using simulation time.
"""

from copy import deepcopy

from advanced_mpc_session import AdvancedMPCSession
from async_spatial_regression import forecast


class ScheduledWindSession(AdvancedMPCSession):

    SHIFT_TIME = 150.0
    EPSILON = 1e-9

    def __init__(self, *args, **kwargs):

        super().__init__(*args, **kwargs)

        self._shift_applied = False
        self._wind_events = []

    def tick(self, dt=0.1):

        if self.status == "RUNNING":

            active = self.controller._active

            t = active.vessel.time

            if not self._shift_applied:

                remaining = self.SHIFT_TIME - t

                if remaining <= self.EPSILON:

                    new_wind = forecast(
                        "shifting_field",
                        self.SHIFT_TIME
                    )

                    revision = self.update_wind(
                        new_wind
                    )

                    self._shift_applied = True

                    event = dict(
                        scheduled_time_s=self.SHIFT_TIME,
                        actual_time_s=t,
                        timing_error_s=(
                            t - self.SHIFT_TIME
                        ),
                        forecast_revision=revision,
                        old_center_m=-30.0,
                        new_center_m=30.0
                    )

                    self._wind_events.append(event)

                    print(
                        "\n=== SCHEDULED WIND SHIFT ===",
                        flush=True
                    )

                    for key, value in event.items():

                        print(
                            f"{key}: {value}",
                            flush=True
                        )

                    print("", flush=True)

                elif remaining < dt:

                    # Prevent a physics step from
                    # crossing the wind-change boundary.
                    dt = remaining

        return super().tick(dt)

    def get_diagnostics(self):

        diagnostics = super().get_diagnostics()

        diagnostics["wind_events"] = deepcopy(
            self._wind_events
        )

        return diagnostics
