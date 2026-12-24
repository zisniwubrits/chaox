"""Host replay. Run from the repo with Python 3 and native GCC on PATH."""
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
import os
import subprocess

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build" / "routes"
OUT.mkdir(parents=True, exist_ok=True)
os.chdir(ROOT)
os.environ["TMP"] = os.environ["TEMP"] = str(OUT)
CC = [os.environ.get("HOST_CC", "gcc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
      "-Itests/host", "-ICore/Inc", "-O1"]


def replay(case):
    first, second, third, side = case
    route = f"{first}{second}{third}"
    exe = OUT / f"race-{route}-{side}.exe"
    subprocess.run([*CC, f"-DCHAOX_ROUTE={route}", f"-DMISSION_RETURN_SIDE={side}",
                    "tests/host/race.c", "Core/Src/mission.c",
                    str(OUT / "track.o"), str(OUT / "motion.o"), "-lm", "-o", str(exe)],
                   check=True)
    subprocess.run([str(exe)], check=True, timeout=20)


if __name__ == "__main__":
    for module in ("track", "motion"):
        subprocess.run([*CC, "-c", f"Core/Src/{module}.c", "-o", str(OUT / (module + ".o"))],
                       check=True)
    for invalid in (146, 266, 245, 3246):
        result = subprocess.run([*CC, f"-DCHAOX_ROUTE={invalid}", "-fsyntax-only",
                                 "Core/Src/mission.c"], capture_output=True)
        if result.returncode == 0 or b"Expected route" not in result.stderr:
            raise RuntimeError(f"route validation failed: {invalid}")
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(replay, product((2, 3), (4, 5), range(6, 10), (2, 3))))
    print("32 route/return combinations x 14 scenarios passed, 4 invalid routes rejected")
