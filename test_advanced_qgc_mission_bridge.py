from advanced_qgc_mission_bridge import convert_upload
from coordinate_transform import LocalCoordinateFrame

def main():
    origin = (54.18, 12.09)
    frame = LocalCoordinateFrame(*origin)
    home = (54.181, 12.091)
    points = [home, frame.local_to_gps(0,15), frame.local_to_gps(10,60)]
    settings = dict(vessel_position=origin, initial_soc=75, initial_speed_mps=1,
                    deadline_s=300, wind_mode='MANUAL', wind_speed=7, wind_direction=270)
    count = 0
    def check(name, condition):
        nonlocal count
        assert condition, name
        count += 1
        print('PASS |', name)
    def rejects(name, upload=points, **changes):
        try:
            convert_upload(upload, **(settings | changes))
        except (ValueError, TypeError):
            check(name, True)
        else:
            check(name, False)
    result = convert_upload(points, **settings)
    c = result.config
    check('Planned Home preserved', result.planned_home == home)
    check('Actual origin preserved', c.origin == origin)
    check('Home excluded from mandatory route', c.waypoints == tuple(points[1:]))
    check('Local geometry preserved', all(abs(a-b)<1e-6 for p,q in zip(c.local_targets(), [(0,15),(10,60)]) for a,b in zip(p,q)))
    check('SOC preserved', c.initial_soc == 75)
    check('Initial speed preserved', c.initial_speed_mps == 1)
    check('Deadline preserved', c.deadline_s == 300)
    check('Manual wind preserved', c.wind.speed == 7 and c.wind.direction == 270 and c.wind.center is None)
    points[1] = home
    check('Upload snapshot independent', c.waypoints[0] != home)
    points[1] = frame.local_to_gps(0,15)
    rejects('Empty upload rejected', [])
    rejects('Home-only upload rejected', [home])
    rejects('Invalid Home rejected', [(100,0), points[1]])
    rejects('Invalid waypoint rejected', [home,(0,181)])
    rejects('Origin waypoint rejected', [home,origin])
    rejects('Duplicate waypoint rejected', [home,points[1],points[1]])
    rejects('LIVE wind rejected', wind_mode='LIVE')
    rejects('SIMULATED wind rejected', wind_mode='SIMULATED')
    rejects('Invalid SOC rejected', initial_soc=101)
    rejects('Invalid deadline rejected', deadline_s=10)
    rejects('Invalid wind rejected', wind_speed=-1)
    print(f'CHECKS PASSED: {count} / 20')

if __name__ == '__main__':
    main()
