"""Program the selected ST-LINK using the same verified image as the offline check."""
import subprocess
import sys
from pathlib import Path
from pyocd.core.helpers import ConnectHelper
from flash_guided import offline

if __name__ == "__main__":
    offline()
    probes = ConnectHelper.get_all_connected_probes(blocking=False)
    if len(probes) != 1:
        raise SystemExit("Connect exactly one robot ST-LINK and power the target logic.")
    print("Cargo R21: isolate all four wheels, both TT motors and the servo rail during programming.")
    subprocess.run([sys.executable, str(Path(__file__).with_name("flash_guided.py")),
                    "flash", "--hardware-ready", "--leave-halted",
                    "--probe-id", probes[0].unique_id,"--frequency","100000"], check=True)

