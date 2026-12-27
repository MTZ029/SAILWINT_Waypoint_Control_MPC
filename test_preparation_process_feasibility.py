import multiprocessing as mp
import pickle
import os

from concurrent.futures import ProcessPoolExecutor
from time import monotonic
from math import isclose

from advanced_qgc_mission import prepare_mission
from advanced_qgc_mission_bridge import convert_upload


def prepare_in_child(config):
    start = monotonic()

    prepared = prepare_mission(config)

    return {
        "pid": os.getpid(),
        "elapsed": monotonic() - start,
        "prepared": prepared
    }


def main():
    count = 0

    def check(ok, label):
        nonlocal count
        assert ok, label
        count += 1
        print("PASS |", label)

    print("PARENT PID:", os.getpid())

    upload = convert_upload(
        [
            (54.18, 12.09),
            (54.18015, 12.09),
            (54.18055, 12.09015)
        ],
        vessel_position=(54.18, 12.09),
        initial_soc=80.,
        initial_speed_mps=1.,
        deadline_s=300.,
        wind_mode="MANUAL",
        wind_speed=7.,
        wind_direction=270.
    )

    config = upload.config

    print("\nPHASE A: Input serialization")

    config_bytes = pickle.dumps(config)
    restored = pickle.loads(config_bytes)

    print("CONFIG SIZE:", len(config_bytes), "bytes")

    check(type(restored) is type(config),
          "Configuration type preserved")

    check(restored.origin == config.origin,
          "Origin preserved")

    check(restored.waypoints == config.waypoints,
          "Waypoints preserved")

    check(restored.deadline_s == config.deadline_s,
          "Deadline preserved")

    check(restored.initial_soc == config.initial_soc,
          "Initial SOC preserved")

    check(restored.initial_speed_mps ==
          config.initial_speed_mps,
          "Initial speed preserved")

    check(
        pickle.dumps(restored.wind)
        == pickle.dumps(config.wind),
        "Wind snapshot preserved"
    )

    check(
        pickle.loads(pickle.dumps(prepare_mission))
        is prepare_mission,
        "Preparation function serializable"
    )

    print("\nPHASE B: Parent reference preparation")

    start = monotonic()

    reference = prepare_mission(config)

    print("REFERENCE TIME:", monotonic() - start)

    prepared_bytes = pickle.dumps(reference)
    restored_prepared = pickle.loads(prepared_bytes)

    print(
        "PREPARED MISSION SIZE:",
        len(prepared_bytes),
        "bytes"
    )

    check(
        type(restored_prepared) is type(reference),
        "Prepared mission type preserved"
    )

    check(
        type(restored_prepared.vessel)
        is type(reference.vessel),
        "Vessel model type preserved"
    )

    check(
        len(restored_prepared.legs)
        == len(reference.legs),
        "Navigation leg count preserved"
    )

    check(
        isclose(
            restored_prepared.predicted_net_energy_wh,
            reference.predicted_net_energy_wh,
            abs_tol=1e-10
        ),
        "Predicted energy preserved"
    )

    print("\nPHASE C: Genuine Windows spawn preparation")

    context = mp.get_context("spawn")

    check(
        context.get_start_method() == "spawn",
        "Spawn context selected"
    )

    children_before = {
        child.pid for child in mp.active_children()
    }

    pool = ProcessPoolExecutor(
        max_workers=1,
        mp_context=context
    )

    try:
        start = monotonic()

        task = pool.submit(
            prepare_in_child,
            config
        )

        result = task.result(timeout=120.)

        total_elapsed = monotonic() - start

        prepared = result["prepared"]

        print("CHILD PID:", result["pid"])
        print("CHILD PREPARATION TIME:", result["elapsed"])
        print("TOTAL ROUND TRIP TIME:", total_elapsed)

        check(
            result["pid"] != os.getpid(),
            "Preparation executed in separate process"
        )

        check(
            type(prepared) is type(reference),
            "Prepared mission transferred to parent"
        )

        check(
            type(prepared.vessel)
            is type(reference.vessel),
            "Vessel model transferred to parent"
        )

        check(
            prepared.config.origin == config.origin,
            "Child result origin correct"
        )

        check(
            prepared.config.waypoints == config.waypoints,
            "Child result waypoints correct"
        )

        check(
            len(prepared.legs) == len(reference.legs),
            "Child route leg count matches reference"
        )

        check(
            isclose(
                prepared.predicted_net_energy_wh,
                reference.predicted_net_energy_wh,
                rel_tol=1e-9,
                abs_tol=1e-9
            ),
            "Child predicted energy matches reference"
        )

        check(
            prepared.vessel.state
            == reference.vessel.state,
            "Initial vessel state matches reference"
        )

        for index, (a, b) in enumerate(
            zip(prepared.legs, reference.legs)
        ):
            print("CHILD LEG", index, ":", a)

            check(
                a.start == b.start
                and a.end == b.end,
                f"Leg {index} geometry preserved"
            )

        print(
            "REFERENCE NET ENERGY:",
            reference.predicted_net_energy_wh
        )

        print(
            "CHILD NET ENERGY:",
            prepared.predicted_net_energy_wh
        )

    finally:
        if "task" in locals() and task.done():
            pool.shutdown(
                wait=True,
                cancel_futures=True
            )
        else:
            pool.kill_workers()

    children_after = {
        child.pid for child in mp.active_children()
    }

    check(
        not (children_after - children_before),
        "No additional active multiprocessing children"
    )

    print("\nACTIVE CHILDREN BEFORE:", children_before)
    print("ACTIVE CHILDREN AFTER:", children_after)

    print(
        f"\nPROCESS FEASIBILITY CHECKS PASSED: {count}"
    )


if __name__ == "__main__":
    mp.freeze_support()
    main()
