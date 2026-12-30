"""Read the AX7020 JTAG ID chain. Never load a bitstream or reset the CPU."""
import re
import subprocess
import sys

commands = [
    "adapter serial 210512180081", "transport select jtag", "adapter speed 500",
    "reset_config none", "tcl_port disabled", "telnet_port disabled", "gdb_port disabled",
    "jtag newtap zynq_pl bs -irlen 6 -expected-id 0x23727093",
    "jtag newtap zynq cpu -irlen 4 -expected-id 0x4ba00477",
    "init", "scan_chain", "shutdown",
]
try:
    result = subprocess.run(
        ["openocd", "-f", "interface/ftdi/digilent_jtag_smt2_nc.cfg",
         "-c", "; ".join(commands)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=10)
except (OSError, subprocess.TimeoutExpired) as error:
    sys.exit(str(error))
ids = re.findall(r"tap/device found: (0x[0-9a-f]+)", result.stdout)
print("JTAG IDs:", ids)
for line in result.stdout.splitlines():
    if line.startswith("Error:") or "TAP zynq" in line:
        print(line)
if result.returncode or ids != ["0x23727093", "0x4ba00477"] or "Error:" in result.stdout:
    sys.exit("JTAG chain incomplete. Do not program.")
