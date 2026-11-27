"""Read B601-DM drive modes and raw feedback through the DM 2.1 SDK."""
from pathlib import Path
from queue import Empty, Queue
import json
import math
import struct
import sys
import time

from dmcan import DmCanContext, dmcan_device_type, dmcan_event_flag


SDK_DIR = Path.home() / 'rebot_console_data/diagnostics/dmcan-2.1'


def query(device, replies, motor, status, register=10, timeout=.5):
    # DaMiao register reads and status refreshes share service ID 0x7ff.
    payload = bytes((motor, 0, 0xcc, 0)) if status else bytes((motor, 0, 0x33, register, 0, 0, 0, 0))
    start = time.monotonic()
    device.send_can(0, 0x7ff, payload)
    deadline = start + timeout
    while (remaining := deadline - time.monotonic()) > 0:
        try:
            received, frame = replies.get(timeout=remaining)
        except Empty:
            break
        if (received < start or frame.can_id != motor + 0x10 or frame.dlen != 8
                or frame.channel != 0 or frame.ext or frame.rtr or frame.canfd):
            continue
        data = bytes(frame.payload[:8])
        if status:
            if data[0] & 0xf == motor and data[:4] not in (
                    bytes((motor, 0, 0x33, 10)), bytes((motor, 0, 0x33, 21))):
                return frame.timestamp, data
        elif data[:4] == payload[:4]:
            if register == 21:
                return struct.unpack_from('<f', data, 4)[0]
            return int.from_bytes(data[4:], 'little')
    raise RuntimeError(f'电机 {motor} 等待有效反馈超时')


def check_rounds(device, replies):
    last_stamp = {}
    for cycle in range(2):
        for motor in range(1, 8):
            mode = query(device, replies, motor, status=False)
            stamp, data = query(device, replies, motor, status=True)
            if cycle and stamp == last_stamp[motor]:
                raise RuntimeError(f'电机 {motor} 两轮反馈时间戳相同')
            last_stamp[motor] = stamp
            print(f'第 {cycle+1} 轮  电机 {motor}  反馈 0x{motor+16:02x}  模式 {mode}'
                  f'  状态码 {data[0] >> 4}  设备时间戳 {stamp}  原始帧 {data.hex()}', flush=True)


def stream_angles(device, replies):
    import select  # The Jetson service holds stdin open for the session.
    limits = [query(device, replies, motor, False, 21) for motor in range(1, 8)]
    if not all(math.isfinite(p) and p > 0 for p in limits):
        raise RuntimeError('电机位置量程无效')
    previous = [None] * 7
    while not select.select([sys.stdin], [], [], 0)[0]:
        started = time.monotonic()
        angles, stamps = [], []
        for motor, limit in enumerate(limits, 1):
            stamp, data = query(device, replies, motor, True)
            if previous[motor-1] == stamp:
                raise RuntimeError(f'电机 {motor} 反馈时间戳未更新')
            raw = int.from_bytes(data[1:3], 'big')
            angles.append(limit * (2 * raw / 65535 - 1))
            stamps.append(stamp)
        previous = stamps
        print(json.dumps(dict(angles=angles, stamps=stamps, sampled=started)), flush=True)
        select.select([sys.stdin], [], [], max(0, 0.02 - (time.monotonic() - started)))


def check(device, read, one_shot_tx=True):
    print('固件', device.get_version(), file=sys.stderr, flush=True)
    time.sleep(1.25)  # Channel status is reported once a second.
    stats = device.get_channel_stats(0)
    if stats is not None and stats.enabled:
        # Release channel 0 if an earlier process exited before running cleanup.
        device.disable_channel(0)
        time.sleep(1.25)
        stats = device.get_channel_stats(0)
    timing = device.get_channel_baudrate_details(0)
    baud = device.get_channel_baudrate(0)
    if stats is None or stats.enabled or timing.mode != 0 or baud.canfd or baud.can_baudrate != 1_000_000:
        raise RuntimeError('需要空闲的通道 0，正常模式，经典 CAN 1 Mbps')
    termination = device.get_can_res(0)
    replies = Queue(maxsize=256)

    def on_receive(_, event):
        if event.frame and not replies.full():
            replies.put_nowait((time.monotonic(), event.frame))

    one_shot = type(timing).from_buffer_copy(timing)
    one_shot.enable_retrans = 0 if one_shot_tx else 1
    subscription = device.subscribe(dmcan_event_flag.RX_FRAME, on_receive, channel_mask=1)
    try:
        if bytes(one_shot) != bytes(timing):
            device.set_channel_baudrate_details(0, one_shot)
            time.sleep(1.25)
        if bytes(device.get_channel_baudrate_details(0)) != bytes(one_shot):
            raise RuntimeError('单次发送设置未生效')
        try:
            device.enable_channel(0, True)
            time.sleep(1.25)
            try:
                if not termination:
                    device.enable_can_res(0, True)
                if not device.get_can_res(0):
                    raise RuntimeError('调试器端终端电阻未生效')
                time.sleep(1.25)
                read(device, replies)
            finally:
                if not termination and device.get_can_res(0):
                    device.enable_can_res(0, False)
                if device.get_can_res(0) != termination:
                    raise RuntimeError('终端电阻未恢复')
        finally:
            device.disable_channel(0)
    finally:
        try:
            if bytes(one_shot) != bytes(timing):
                device.set_channel_baudrate_details(0, timing)
                time.sleep(1.25)
            if bytes(device.get_channel_baudrate_details(0)) != bytes(timing):
                raise RuntimeError('通道参数未恢复')
        finally:
            subscription.cancel()


def main(stream=False):
    with DmCanContext(str(SDK_DIR / 'libdmcan.so')) as ctx:
        if ctx.find_devices(dmcan_device_type.USB2CANFD_S) != 1:
            raise RuntimeError('需要连接一台单通道达妙 USB2CANFD-S')
        device = ctx.get_device(0)
        device.set_uart_auto_open(False)
        device.open()
        try:
            check(device, stream_angles if stream else check_rounds)
        finally:
            device.close()
    if not stream:
        print('7 台电机两轮只读通信通过，调试器已关闭。')


if __name__ == '__main__':
    try:
        main('--stream' in sys.argv[1:])
    except Exception as error:
        if '--stream' in sys.argv[1:]:
            print(json.dumps(dict(error=str(error))), flush=True)
        sys.exit(str(error))
