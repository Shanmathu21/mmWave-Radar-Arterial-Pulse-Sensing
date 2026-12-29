"""Ask the running firmware to enter the STM32 USB DFU bootloader, and wait until it has left the COM port.

Then flash straight away (no STM32CubeProgrammer needed), e.g. in PowerShell from firmware/firmware_v2:
  python host/enter_dfu.py; & <path>\\dfu-util.exe -d 0483:df11 -a 0 -s 0x08000000:leave -D build\\fw_v2.bin
"""

import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fyp_proto as fp  # noqa: E402

port, _ = fp.find_port()
if not port:
    print("board not running on USB (already in DFU mode?) - continuing")
    sys.exit(0)
s = fp.open_port(port)
time.sleep(0.5)
s.write(fp.make_cmd(fp.CMD_BOOTLOADER, b"DFU!"))
try:
    s.close()
except Exception:
    pass
# Wait (at most 8 s) for the CDC COM port to disappear.
t0 = time.time()
while fp.find_port()[0] and time.time() - t0 < 8:
    time.sleep(0.2)
time.sleep(2.0)  # give the DFU device time to enumerate
print("board switched to DFU mode")
