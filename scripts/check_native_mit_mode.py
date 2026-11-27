"""Probe volatile MIT mode and watchdog registers while the selected drive is disabled."""
import struct
import time

from check_dm_can import SDK_DIR, DmCanContext, check, dmcan_device_type, query


def set_register(dev, replies, motor, rid, expected):
    dev.send_can(0, 0x7ff, bytes((motor, 0, 0x55, rid)) + struct.pack("<I", expected))
    time.sleep(.05)
    actual = query(dev, replies, motor, False, rid)
    if actual != expected:
        raise RuntimeError(f"motor {motor} register {rid}: expected {expected}, read {actual}")


def disabled(dev, replies, motor):
    _, raw = query(dev, replies, motor, True)
    if raw[0] >> 4:
        raise RuntimeError(f"motor {motor} is not disabled: {raw.hex()}")


def probe(dev, replies):
    motor = 1
    disabled(dev, replies, motor)
    mode = query(dev, replies, motor, False, 10)
    timeout = query(dev, replies, motor, False, 9)
    try:
        set_register(dev, replies, motor, 9, 2000)
        set_register(dev, replies, motor, 10, 1)
        disabled(dev, replies, motor)
        print("MIT and 100 ms watchdog read back while disabled")
    finally:
        try:
            set_register(dev, replies, motor, 10, mode)
        finally:
            set_register(dev, replies, motor, 9, timeout)
        disabled(dev, replies, motor)
        print("restored", mode, timeout)


if __name__ == "__main__":
    with DmCanContext(str(SDK_DIR / "libdmcan.so")) as ctx:
        if ctx.find_devices(dmcan_device_type.USB2CANFD_S) != 1:
            raise RuntimeError("expected one adapter")
        dev = ctx.get_device(0)
        dev.set_uart_auto_open(False)
        dev.open()
        try:
            check(dev, probe)
        finally:
            dev.close()
