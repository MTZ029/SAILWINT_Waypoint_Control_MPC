"""SAILWINT hierarchical control simulation (synthetic environment only)."""
import argparse
import csv
import math
import time
import mpc_route_controller as mpc
from predictive_wind_field import get_predicted_wind
from vessel_dynamics import calculate_vessel_dynamics, update_velocity, RESISTANCE_COEFFICIENT
from speed_controller import PISpeedController
from navigation_controller import calculate_rudder, MAX_RUDDER, WAYPOINT_RADIUS
from energy_model import BatteryEnergyModel, calculate_electrical_power

DT = 0.1
TURN_GAIN = 0.4
GOAL_RADIUS = 2.0
PHYSICAL_DEADLINE = mpc.DEADLINE
PLANNING_DEADLINE = PHYSICAL_DEADLINE - 300.0
LOG_EVERY = 10


def run_mission(disturbed=False):
    position = tuple(mpc.START)
    heading = 270.0
    velocity = 0.0
    step = 0
    distance = 0.0
    controller = PISpeedController()
    battery = BatteryEnergyModel(mpc.BATTERY_CAPACITY)
    segments = []
    iteration = 0
    next_replan = 0
    history = []
    failure = ''
    max_thrust = max_rudder = max_speed = 0.0
    squared_error = 0.0
    original_deadline = mpc.DEADLINE
    mpc.DEADLINE = PLANNING_DEADLINE
    filename = 'integrated_disturbed_log.csv' if disturbed else 'integrated_nominal_log.csv'
    try:
        while step * DT < PHYSICAL_DEADLINE - 1e-8:
            t = step * DT
            if math.dist(position, mpc.GOAL) <= GOAL_RADIUS:
                break
            if step >= next_replan or not segments:
                iteration += 1
                clock = time.perf_counter()
                plan = mpc.solve_mpc(position, t, battery.remaining_energy_wh, segments)
                # Explicit fallback: spend the reserve only if needed.
                if plan is None and mpc.DEADLINE < PHYSICAL_DEADLINE:
                    print('Planning target infeasible; releasing time reserve.')
                    mpc.DEADLINE = PHYSICAL_DEADLINE
                    plan = mpc.solve_mpc(position, t, battery.remaining_energy_wh, segments)
                if plan is None:
                    failure = 'No feasible remaining plan'
                    break
                segments = list(plan['segments'])
                next_replan = step + round(mpc.REPLAN_INTERVAL / DT)
                print(f'MPC {iteration:02d} | t={t/60:.3f} min | position={position[0]:.2f},{position[1]:.2f} | target={segments[0]["end"]} | speed={segments[0]["speed"]:.2f} | predicted arrival={plan["arrival_time"]/60:.3f} min | solve={time.perf_counter()-clock:.3f}s')
            target = segments[0]['end']
            radius = GOAL_RADIUS if tuple(target) == tuple(mpc.GOAL) else WAYPOINT_RADIUS
            if math.dist(position, target) <= radius:
                segments.pop(0)
                continue
            dx, dy = target[0]-position[0], target[1]-position[1]
            desired = math.degrees(math.atan2(dx, dy)) % 360
            heading_error, rudder = calculate_rudder(heading, desired)
            reference = segments[0]['speed']
            control = controller.update(reference, velocity, DT)
            thrust = control['thrust']
            wind = get_predicted_wind(*position, t)
            resistance = RESISTANCE_COEFFICIENT
            if disturbed and mpc.DISTURBANCE_START <= t < mpc.DISTURBANCE_END:
                resistance /= mpc.DISTURBANCE_FACTOR ** 2
            dynamics = calculate_vessel_dynamics(velocity, heading, thrust, wind['wind_speed_mps'], wind['wind_direction_deg'], resistance_coefficient=resistance)
            new_velocity = update_velocity(velocity, dynamics['acceleration'], DT)
            new_heading = (heading + TURN_GAIN * rudder * DT) % 360
            mean_velocity = (velocity + new_velocity) / 2
            mean_heading = math.radians(heading + TURN_GAIN * rudder * DT / 2)
            power = calculate_electrical_power(thrust, mean_velocity)['electrical_power']
            if not all(map(math.isfinite, (new_velocity, new_heading, power, thrust, rudder))):
                failure = 'Nonfinite state or control'
                break
            if power * DT / 3600 > battery.remaining_energy_wh:
                failure = 'Insufficient battery energy'
                break
            battery.update(power, DT)
            position = (position[0] + mean_velocity * math.sin(mean_heading) * DT,
                        position[1] + mean_velocity * math.cos(mean_heading) * DT)
            distance += abs(mean_velocity) * DT
            squared_error += (reference - velocity)**2
            max_thrust = max(max_thrust, thrust)
            max_rudder = max(max_rudder, abs(rudder))
            max_speed = max(max_speed, abs(new_velocity))
            step += 1
            velocity, heading = new_velocity, new_heading
            row = dict(iteration=iteration, time_s=step*DT, x=position[0], y=position[1],
                       reference_speed=reference, actual_speed=velocity, reference_heading=desired,
                       heading=heading, heading_error=heading_error, rudder=rudder, thrust=thrust,
                       acceleration=dynamics['acceleration'], wind_speed=wind['wind_speed_mps'],
                       resistance_coefficient=resistance, electrical_power=power,
                       energy_consumed_wh=battery.energy_consumed_wh, soc=battery.soc,
                       goal_error_m=math.dist(position, mpc.GOAL))
            if step % LOG_EVERY == 0 or row['goal_error_m'] <= GOAL_RADIUS:
                history.append(row)
    finally:
        mpc.DEADLINE = original_deadline
        if history:
            with open(filename, 'w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=list(history[0]))
                writer.writeheader()
                writer.writerows(history)
    elapsed = step * DT
    error = math.dist(position, mpc.GOAL)
    success = (not failure and error <= GOAL_RADIUS and elapsed <= PHYSICAL_DEADLINE
               and not battery.depleted and max_thrust <= mpc.MAX_THRUST and max_rudder <= MAX_RUDDER)
    print('\nINTEGRATED MISSION RESULTS')
    print(f'Disturbance: {disturbed}')
    print(f'Mission: {"SUCCESS" if success else "FAILED"}')
    print(f'Final position error: {error:.4f} m')
    print(f'Mission duration: {elapsed/60:.4f} min')
    print(f'Planning target reached: {success and elapsed <= PLANNING_DEADLINE}')
    print(f'Physical time reserve: {PHYSICAL_DEADLINE-elapsed:.2f} s')
    print(f'Distance: {distance/1000:.4f} km')
    print(f'Energy: {battery.energy_consumed_wh:.4f} Wh | SOC: {battery.soc:.4f}%')
    print(f'Max thrust: {max_thrust:.4f} N | Max rudder: {max_rudder:.4f} deg')
    print(f'Max absolute speed: {max_speed:.4f} m/s')
    print(f'Speed tracking RMSE: {math.sqrt(squared_error/max(step,1)):.5f} m/s')
    print(f'MPC solves: {iteration} | Integration steps: {step}')
    if failure:
        print(f'Reason: {failure}')
    if history:
        print(f'Saved: {filename}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--disturbed', action='store_true')
    run_mission(parser.parse_args().disturbed)
