"""Flash the application image (application flash region only, no mass erase) and start it.

Usage: python host/flash.py [--dfu] [build/fw_v2.bin]      (paths relative to firmware/firmware_v2)
  default: ST-Link SWD.
  --dfu:   USB-C system bootloader (the running app is asked to enter it via CMD_BOOTLOADER;
           otherwise hold BOOT while plugging USB-C).
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stlink  # noqa: E402

args = [a for a in sys.argv[1:] if a != "--dfu"]
dfu = "--dfu" in sys.argv
img = os.path.abspath(
    args[0] if args else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "build", "fw_v2.bin")
)
if dfu:
    import time
    import fyp_proto as fp

    port, _ = fp.find_port()
    if port:  # application running: ask it to enter the bootloader (no BOOT button)
        s = fp.open_port(port)
        time.sleep(0.5)
        s.write(fp.make_cmd(fp.CMD_BOOTLOADER, b"DFU!"))
        try:
            s.close()
        except Exception:
            pass
        print("sent CMD_BOOTLOADER; waiting for DFU device ...")
        time.sleep(4)
    print(f"DFU device serial {stlink.connect_dfu()}; flashing {img} ({os.path.getsize(img)} B)")
else:
    # ST-Link SWD: NORMAL mode resets and halts the core before programming.
    print(f"target {stlink.connect(mode=stlink.NORMAL)} V; flashing {img} ({os.path.getsize(img)} B)")
stlink.flash_app(img)
print("programmed + verified; starting application")
if dfu:
    rc = stlink.execute()
    print(f"bootloader GO 0x08000000 rc={rc}")
else:
    stlink.reset_run()
stlink.disconnect()
