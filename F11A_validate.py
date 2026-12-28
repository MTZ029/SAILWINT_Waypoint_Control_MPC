import ast
import hashlib
import json
import os
import re
import subprocess
import sys
import time
import zipfile

from pathlib import Path
from datetime import datetime

root = Path.cwd()
stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
stage = root / "data" / "chapter18" / f"F11A_{stamp}"
stage.mkdir(parents=True, exist_ok=False)

def hashes():
    return {
        p.name: hashlib.sha256(p.read_bytes()).hexdigest()
        for p in sorted(root.glob("*.py"))
    }

def dump(name, value):
    (stage / name).write_text(
        json.dumps(value, indent=2),
        encoding="utf-8"
    )

before = hashes()
dump("source_hashes_before.json", before)

groups = {
    "01_physics_and_timing": [
        "test_adaptive_latency.py",
        "test_adaptive_supervisor.py",
        "test_async_mpc_supervisor.py",
        "test_future_state_predictor.py",
        "test_numerical_state_equivalence.py",
        "test_final_timing_semantics.py",
        "test_advanced_offgrid_activation.py",
    ],
    "02_weather_and_energy": [
        "test_forecast_revision.py",
        "test_pipeline_forecast_revision.py",
        "test_supervisor_forecast_revision.py",
        "test_weather_aware_controller.py",
        "test_energy_aware_acceptance.py",
        "test_energy_activation_protection.py",
        "test_energy_pipeline_integration.py",
        "test_energy_aware_fault_injection.py",
        "test_energy_supervisor_diagnostics.py",
        "test_safe_route_switching.py",
    ],
    "03_mission_and_commands": [
        "test_advanced_mission_controller.py",
        "test_advanced_mpc_session.py",
        "test_advanced_qgc_adapter.py",
        "test_advanced_qgc_pause_abort.py",
        "test_advanced_qgc_replacement_regression.py",
        "test_advanced_command_protocol.py",
        "test_advanced_command_manager.py",
        "test_advanced_command_lifecycle.py",
        "test_advanced_priority_abort_integration.py",
        "test_advanced_command_replay.py",
    ],
    "04_communication_and_telemetry": [
        "test_advanced_qgc_communication.py",
        "test_advanced_mavlink_commands.py",
        "test_advanced_mavlink_entrypoint.py",
        "test_advanced_mavlink_telemetry.py",
        "test_advanced_physical_telemetry.py",
        "test_advanced_mpc_diagnostics.py",
        "test_advanced_route_identity.py",
        "test_advanced_route_publisher.py",
        "test_advanced_route_combined_lifecycle.py",
        "test_advanced_mavlink_route_udp.py",
    ],
    "05_numerical_execution": [
        "test_advanced_udp_numerical_full_mission.py",
        "test_advanced_numerical_route_udp.py",
    ],
}

results = []
started = time.monotonic()

print("=" * 60, flush=True)
print("F11A FINAL CONSOLIDATED REGRESSION", flush=True)
print("=" * 60, flush=True)

syntax_errors = []

for p in sorted(root.glob("*.py")):
    try:
        ast.parse(p.read_text(encoding="utf-8-sig"))
    except Exception as exc:
        syntax_errors.append({
            "file": p.name,
            "error": str(exc)
        })

dump("syntax_errors.json", syntax_errors)

print(f"Python files inventoried: {len(before)}")
print(f"Syntax errors: {len(syntax_errors)}")

for group, tests in groups.items():

    print(f"\n=== {group} ===", flush=True)

    for name in tests:

        path = root / name
        evidence = stage / group / path.stem
        evidence.mkdir(parents=True, exist_ok=True)

        print(f"RUNNING: {name}", flush=True)

        t0 = time.monotonic()
        code = None

        if not path.is_file():
            status = "MISSING"
        else:
            env = os.environ.copy()
            source = path.read_text(encoding="utf-8-sig")

            keys = set(re.findall(
                r"SAILWINT_[A-Z_]*EVIDENCE",
                source
            ))

            keys.add("SAILWINT_TEST_EVIDENCE")

            for key in keys:
                env[key] = str(evidence)

            try:
                with (
                    (evidence / "stdout.txt").open("wb") as out,
                    (evidence / "stderr.txt").open("wb") as err
                ):
                    proc = subprocess.run(
                        [sys.executable, "-u", str(path)],
                        cwd=root,
                        env=env,
                        stdout=out,
                        stderr=err,
                        timeout=600
                    )

                code = proc.returncode
                status = "PASS" if code == 0 else "FAIL"

            except subprocess.TimeoutExpired:
                status = "TIMEOUT"

            except Exception as exc:
                status = "ERROR"
                (evidence / "error.txt").write_text(
                    repr(exc),
                    encoding="utf-8"
                )

        elapsed = time.monotonic() - t0

        result = {
            "group": group,
            "module": name,
            "status": status,
            "exit_code": code,
            "elapsed_s": elapsed
        }

        results.append(result)
        dump("regression_results.json", results)

        print(
            f"{status} | {name} | {elapsed:.2f} s",
            flush=True
        )

        if status != "PASS":
            errfile = evidence / "stderr.txt"
            if errfile.exists():
                print(
                    errfile.read_text(
                        encoding="utf-8",
                        errors="replace"
                    )[-3000:],
                    flush=True
                )

after = hashes()
dump("source_hashes_after.json", after)

changed = sorted(
    name for name in set(before) | set(after)
    if before.get(name) != after.get(name)
)

passed = sum(r["status"] == "PASS" for r in results)
failed = [r for r in results if r["status"] != "PASS"]

for label, command in [
    ("git_status", ["git", "status", "--short"]),
    ("git_diff", ["git", "diff"]),
    ("git_head", ["git", "rev-parse", "HEAD"]),
    ("git_tags", ["git", "tag"]),
    ("git_tracked_files", ["git", "ls-files"]),
    ("dependencies", [sys.executable, "-m", "pip", "freeze"]),
    ("dependency_check", [sys.executable, "-m", "pip", "check"]),
]:
    p = subprocess.run(
        command,
        capture_output=True,
        text=True,
        errors="replace"
    )

    (stage / f"{label}.txt").write_text(
        p.stdout + "\n" + p.stderr,
        encoding="utf-8"
    )

    if label == "dependency_check":
        dependency_ok = p.returncode == 0

sources = stage / "sources"
sources.mkdir()

for p in root.glob("*.py"):
    (sources / p.name).write_bytes(p.read_bytes())

for p in root.glob("*.ps1"):
    (sources / p.name).write_bytes(p.read_bytes())

summary = {
    "modules_total": len(results),
    "modules_passed": passed,
    "modules_failed": len(failed),
    "failed_modules": failed,
    "python_files": len(before),
    "syntax_errors": syntax_errors,
    "changed_python_files": changed,
    "dependency_check_passed": dependency_ok,
    "elapsed_s": time.monotonic() - started,
    "checkpoint_ready": (
        not failed
        and not changed
        and not syntax_errors
        and dependency_ok
    ),
    "git_commits_created": 0
}

dump("summary.json", summary)

archive = root / f"F11A_FINAL_REGRESSION_{stamp}.zip"

with zipfile.ZipFile(
    archive, "w", zipfile.ZIP_DEFLATED
) as z:
    for p in sorted(stage.rglob("*")):
        if p.is_file():
            z.write(p, p.relative_to(stage))

with zipfile.ZipFile(archive) as z:
    assert z.testzip() is None

print("\n" + "=" * 60)
print("F11A FINAL REGRESSION COMPLETE")
print(f"Modules passed: {passed}/{len(results)}")
print(f"Modules failed: {len(failed)}")
print(f"Python files protected: {len(before)}")
print(f"Source modifications: {len(changed)}")
print(f"Syntax errors: {len(syntax_errors)}")
print(f"Dependency check: {dependency_ok}")
print(f"Checkpoint ready: {summary['checkpoint_ready']}")
print(f"Runtime: {summary['elapsed_s']:.2f} s")
print("Git commits: 0")
print(f"Archive: {archive}")
print("=" * 60)

sys.exit(0 if summary["checkpoint_ready"] else 1)
