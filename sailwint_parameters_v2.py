"""
SAILWINT physical parameters.

Preliminary engineering model.
Not calibrated for real-world vessel operation.
"""

from dataclasses import dataclass
from functools import cached_property
import math


@dataclass(frozen=True)
class SailwintParameters:

    # Reported prototype specifications
    vessel_mass_kg: float = 300.0
    vessel_length_m: float = 5.5

    number_of_turbines: int = 2
    rotor_diameter_m: float = 2.2

    turbine_rated_power_w: float = 1500.0
    turbine_rated_wind_mps: float = 14.0

    number_of_thrusters: int = 2
    thruster_rated_power_w: float = 1000.0

    # Standard atmospheric assumption
    air_density: float = 1.225

    # Provisional turbine parameters
    turbine_cut_in_mps: float = 3.0
    turbine_cut_out_mps: float = 25.0
    yaw_power_exponent: float = 3.0

    @cached_property
    def rotor_area_m2(self):
        return math.pi * self.rotor_diameter_m**2 / 4.0

    @cached_property
    def total_rotor_area_m2(self):
        return self.number_of_turbines * self.rotor_area_m2

    @cached_property
    def effective_power_coefficient(self):
        available_power = (
            0.5
            * self.air_density
            * self.rotor_area_m2
            * self.turbine_rated_wind_mps**3
        )

        return self.turbine_rated_power_w / available_power

    @cached_property
    def total_rated_generation_w(self):
        return (
            self.number_of_turbines
            * self.turbine_rated_power_w
        )

    @cached_property
    def total_rated_thruster_power_w(self):
        return (
            self.number_of_thrusters
            * self.thruster_rated_power_w
        )


PARAMETERS = SailwintParameters()
