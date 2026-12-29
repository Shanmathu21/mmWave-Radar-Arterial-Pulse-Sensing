"""Thin wrapper around STM32CubeProgrammer_API.dll (C:\\cube_programmer\\api\\lib) via ctypes.

Struct layouts copied from C:\\cube_programmer\\api\\include\\CubeProgrammer_API.h (v2.21.0).
SAFETY: this module exposes NO mass erase, option-byte or read-unprotect functions on purpose.
Flash writes are restricted to [APP_START, APP_END).
"""

import ctypes as C
import os
import struct
import time

LIB = r"C:\cube_programmer\api\lib"
APP_START, APP_END = 0x08000000, 0x08200000  # whole 2 MB user flash; never option bytes / system memory

_api = None


class _Freq(C.Structure):
    """The ``freq`` member of debugConnectParameters (layout from CubeProgrammer_API.h; field names shortened)."""

    _fields_ = [("a", C.c_uint * 12), ("b", C.c_uint), ("c", C.c_uint * 12), ("d", C.c_uint)]


class _DCP(C.Structure):
    """debugConnectParameters: one ST-Link probe entry and the settings passed to connectStLink."""

    _fields_ = [
        ("dbgPort", C.c_int),
        ("index", C.c_int),
        ("serialNumber", C.c_char * 33),
        ("firmwareVersion", C.c_char * 20),
        ("targetVoltage", C.c_char * 5),
        ("accessPortNumber", C.c_int),
        ("accessPort", C.c_int),
        ("connectionMode", C.c_int),
        ("resetMode", C.c_int),
        ("isOldFirmware", C.c_int),
        ("freq", _Freq),
        ("frequency", C.c_int),
        ("isBridge", C.c_int),
        ("shared", C.c_int),
        ("board", C.c_char * 100),
        ("DBG_Sleep", C.c_int),
        ("speed", C.c_int),
    ]


# Display callbacks required by the API (init, log message, progress bar).
_INIT, _LOG, _BAR = C.CFUNCTYPE(None), C.CFUNCTYPE(None, C.c_int, C.c_wchar_p), C.CFUNCTYPE(None, C.c_int, C.c_int)


class _CB(C.Structure):
    """displayCallBacks struct passed to setDisplayCallbacks."""

    _fields_ = [("i", _INIT), ("l", _LOG), ("b", _BAR)]


_logs = []  # (level, message) pairs from the API log callback; used in error messages
_cb = (_INIT(lambda: None), _LOG(lambda t, s: _logs.append((t, s))), _BAR(lambda x, n: None))

HOTPLUG, NORMAL = 1, 0  # debugConnectMode
SOFTWARE_RESET, HARDWARE_RESET = 0, 1


def _load():
    """Load the DLL once (register callbacks, set ctypes argtypes) and return the cached handle."""
    global _api
    if _api:
        return _api
    os.chdir(LIB)  # API locates its device database relative to cwd
    os.add_dll_directory(LIB)
    api = C.CDLL(os.path.join(LIB, "CubeProgrammer_API.dll"))
    api.setDisplayCallbacks(_CB(*_cb))
    api.setVerbosityLevel(1)
    api.setLoadersPath(b"./.")
    api.getStLinkList.argtypes = [C.POINTER(C.POINTER(_DCP)), C.c_int]
    api.connectStLink.argtypes = [_DCP]
    api.readMemory.argtypes = [C.c_uint, C.POINTER(C.POINTER(C.c_ubyte)), C.c_uint]
    api.writeMemory.argtypes = [C.c_uint, C.c_char_p, C.c_uint]
    api.freeLibraryMemory.argtypes = [C.c_void_p]
    api.reset.argtypes = [C.c_int]
    api.downloadFile.argtypes = [C.c_wchar_p, C.c_uint, C.c_uint, C.c_uint, C.c_wchar_p]
    _api = api
    return api


def connect(khz=480, mode=HOTPLUG, reset=SOFTWARE_RESET, tries=5):
    """Connect to the first ST-Link in the list over SWD.

    mode=HOTPLUG: attach without reset/halt. mode=NORMAL: reset (software, NRST not on P1) + halt.

    Args:
        khz: SWD frequency written to the probe's ``frequency`` field.
        mode: HOTPLUG or NORMAL (debugConnectMode).
        reset: SOFTWARE_RESET or HARDWARE_RESET.
        tries: number of attempts, 0.3 s apart.

    Returns:
        The target voltage string reported by the probe.

    Raises:
        ConnectionError: if every attempt failed.
    """
    api = _load()
    for _ in range(tries):
        lst = C.POINTER(_DCP)()
        if api.getStLinkList(C.byref(lst), 0) > 0:
            p = lst[0]
            p.dbgPort, p.connectionMode, p.resetMode, p.frequency, p.shared = 1, mode, reset, khz, 0
            if api.connectStLink(p) == 0:
                return p.targetVoltage.decode(errors="replace").strip("\x00 ")
        api.deleteInterfaceList()
        time.sleep(0.3)
    raise ConnectionError("ST-Link connect failed (close STM32CubeProgrammer, check SWD wires)")


def disconnect():
    """Disconnect from the target and free the API's interface list."""
    api = _load()
    api.disconnect()
    api.deleteInterfaceList()


def _retry(fn, what):
    """Call fn until it returns 0 (up to 20 tries, 10 ms apart); raise IOError(what) if it never does."""
    for _ in range(20):
        if fn() == 0:
            return
        time.sleep(0.01)
    raise IOError(what)


def read(addr, n):
    """Read n bytes of target memory starting at addr and return them as bytes."""
    api = _load()
    b = C.POINTER(C.c_ubyte)()
    _retry(lambda: api.readMemory(addr, C.byref(b), n), f"read 0x{addr:08X}")
    data = bytes(b[:n])
    api.freeLibraryMemory(b)
    return data


def rd32(addr):
    """Read one little-endian 32-bit word from addr."""
    return struct.unpack("<I", read(addr, 4))[0]


def write(addr, data):
    """Write bytes to target memory (RAM / peripheral registers).

    Raises:
        PermissionError: if addr lies in [APP_START, 0x1FFFFFFF) (flash and system memory) or in the
            flash-interface registers [0x52002000, 0x52003000). Only the start address is checked.
        IOError: if the write still fails after retries.
    """
    if APP_START <= addr < 0x1FFFFFFF or addr >= 0x52002000 and addr < 0x52003000:
        raise PermissionError("use flash_app() for flash; flash-interface registers are off-limits")
    _retry(lambda: _load().writeMemory(addr, data, len(data)), f"write 0x{addr:08X}")


def wr32(addr, v):
    """Write one little-endian 32-bit word (v masked to 32 bits) to addr."""
    write(addr, struct.pack("<I", v & 0xFFFFFFFF))


def flash_app(path, addr=APP_START):
    """Program a .bin/.hex/.elf with verify. Only the sectors the image covers are erased (no mass erase).

    Args:
        path: image file.
        addr: load address; addr + file size must lie within [APP_START, APP_END).

    Raises:
        PermissionError: if the image would fall outside the application flash region.
        IOError: if downloadFile fails (the message includes the last API log lines).
    """
    size = os.path.getsize(path)
    if not (APP_START <= addr and addr + size <= APP_END):
        raise PermissionError("image outside the application flash region")
    rc = _load().downloadFile(os.path.abspath(path), addr, 0, 1, "")  # skipErase=0, verify=1
    if rc != 0:
        raise IOError(f"downloadFile failed rc={rc}: " + " | ".join(s for _, s in _logs[-5:] if s))


def reset_run():
    """Issue a software reset so the target runs from flash."""
    _load().reset(SOFTWARE_RESET)


class _DfuInfo(C.Structure):
    """dfuDeviceInfo from CubeProgrammer_API.h: one entry of getDfuDeviceList."""

    _fields_ = [
        ("usbIndex", C.c_char * 10),
        ("busNumber", C.c_int),
        ("addressNumber", C.c_int),
        ("productId", C.c_char * 100),
        ("serialNumber", C.c_char * 100),
        ("dfuVersion", C.c_uint),
    ]


def connect_dfu():
    """Connect to the STM32 system bootloader over USB DFU (board in BOOT0=1 mode, 0483:DF11).

    Returns:
        The serial number string of the first DFU device found.

    Raises:
        ConnectionError: if no DFU device is found or the connection fails.
    """
    api = _load()
    api.getDfuDeviceList.argtypes = [C.POINTER(C.POINTER(_DfuInfo)), C.c_int, C.c_int]
    api.connectDfuBootloader.argtypes = [C.c_char_p]
    lst = C.POINTER(_DfuInfo)()
    n = api.getDfuDeviceList(C.byref(lst), 0xDF11, 0x0483)
    if n <= 0:
        raise ConnectionError("no DFU device (hold BOOT while plugging USB-C)")
    d = lst[0]
    rc = api.connectDfuBootloader(d.usbIndex)
    if rc != 0:
        raise ConnectionError(f"DFU connect failed rc={rc}")
    return d.serialNumber.decode(errors="replace").strip("\x00 ")


def execute(addr=APP_START):
    """Ask the bootloader to jump to the application at addr (DFU 'leave') and return the API result code."""
    _load().execute.argtypes = [C.c_uint]
    return _load().execute(addr)
