"""Supported-arm commissioning pulse. Only runs when explicitly invoked; never saves flash."""
import argparse
import csv
import math
import time
from pathlib import Path

from check_dm_can import SDK_DIR, DmCanContext, check, dmcan_device_type, query
from native_feedback_cycle import FeedbackCycle, PERIOD, wait_slot
from check_native_gravity import ArmModel, field, register_float
from check_native_mit_mode import disabled, set_register

PULSE_SPEED_LIMIT_RAD_S = 1.0

def torque_frame(value, maximum):
    # MIT kp=kd=0: no position or velocity target can produce additional torque.
    word = (0x8000 << 48) | (0x800 << 36) | field(value, -maximum, maximum, 12)
    return word.to_bytes(8, "big")


def check_console_stop(supervised):
    if supervised:
        import select
        import sys
        if select.select([sys.stdin], [], [], 0)[0]:
            raise RuntimeError("控制台已停止测试")


def pulse(dev, replies, model, stage, supervised=False):
    fraction, duration, ramp, cap = {10: (.10, 1., .3, .8), 25: (.25, 2., .65, 1.8), 50: (.50, 3., 1., 3.6), 100: (1., 3., 1.25, 3.6)}[stage]
    caps = [0.1, 1.5, 7.4, 2.2, 0.1, 0.1] if stage == 100 else [cap] * 6
    motors = range(1, 7)
    saved, limits, armed, previous = {}, {}, [], {}
    samples = []
    report_dir = Path.home() / "rebot_console_data" / "diagnostics"
    report_dir.mkdir(parents=True, exist_ok=True)
    report = report_dir / f"supported-gravity-{stage}-{time.time_ns()}.csv"
    last_command = [0.] * 6
    def feedback(motor, state, packet=None):
        if packet is None:
            stamp, raw = query(dev, replies, motor, True)
            received = time.monotonic()
        else:
            stamp, raw, received = packet
        if raw[0] >> 4 != state or stamp == previous.get(motor):
            raise RuntimeError(f"invalid feedback motor {motor}: {raw.hex()}")
        previous[motor] = stamp
        p, v, t = limits[motor]
        row = (p*(2*int.from_bytes(raw[1:3],"big")/65535-1),
                v*(2*((raw[3]<<4)|(raw[4]>>4))/4095-1),
                t*(2*(((raw[4]&15)<<8)|raw[5])/4095-1))
        samples.append((received, motor, stamp, raw.hex(), *row, last_command[motor-1]))
        return row
    try:
        for m in motors:
            disabled(dev, replies, m)
            limits[m] = [register_float(dev,replies,m,r) for r in (21,22,23)]
            if not all(math.isfinite(x) and x>0 for x in limits[m]):
                raise RuntimeError("invalid motor ranges")
            saved[m] = tuple(query(dev,replies,m,False,r) for r in (10,9))
            set_register(dev,replies,m,9,2000)
            set_register(dev,replies,m,10,1)
        starts = [feedback(m,0)[0] for m in motors]
        if stage == 100 and not all(abs(t) <= limit for t, limit in zip(model.gravity(starts), caps)):
            raise RuntimeError("initial pose outside verified pulse envelope")
        for m in motors:
            check_console_stop(supervised)
            armed.append(m)
            dev.send_can(0,m,b'\xff'*7+b'\xfc')
            dev.send_can(0,m,torque_frame(0,limits[m][2]))
        start = slot = time.monotonic()
        cycle = FeedbackCycle(motors)
        count = 0
        peak = [0.]*6
        measured = [[] for _ in motors]
        requested = [[] for _ in motors]
        displacement = 0.
        while slot < start + duration:
            wait_slot(slot)
            check_console_stop(supervised)
            now = slot
            slot += PERIOD
            packets = cycle.read(dev, replies, now, 1)
            if packets is None:
                continue  # No new torque command on incomplete feedback.
            rows = [feedback(m, 1, packets[m]) for m in motors]
            q=[row[0] for row in rows]
            for m_idx, (row, limit) in enumerate(zip(rows, caps), 1):
                if abs(row[2]) > limit + .5:
                    raise RuntimeError(
                        f"J{m_idx} 反馈力矩超出脉冲包络: 当前 {row[2]:+.3f} Nm，上限 ±{limit + .5:.2f} Nm"
                    )
            displacement=max(displacement,max(abs(a-b) for a,b in zip(q,starts)))
            for index, (position, velocity, torque) in enumerate(rows):
                delta = position - starts[index]
                if abs(delta) > .045 or abs(velocity) > PULSE_SPEED_LIMIT_RAD_S:
                    raise RuntimeError(
                        f"J{index + 1} movement cutoff at {now - start:.3f}s: "
                        f"delta={delta:+.5f} rad, speed={velocity:+.4f} rad/s, "
                        f"feedback torque={torque:+.3f} Nm, peak commands={peak}"
                    )
            elapsed = now - start
            scale = fraction * max(0, min(1, elapsed/ramp, (duration-elapsed)/ramp))
            gravity = model.gravity(q)
            if time.monotonic() >= slot:
                raise RuntimeError("gravity calculation exceeded period")
            for m,t in zip(motors,gravity):
                limit = caps[m-1]
                if stage == 100 and not abs(t) <= limit:
                    raise RuntimeError(f"J{m} 重力计算超出脉冲上限: 需要 {t:+.3f} Nm，上限 ±{limit:.2f} Nm")
                value=max(-limit,min(limit,float(t)*scale))
                if ramp + .1 < elapsed < duration - ramp:
                    actual = rows[m-1][2]
                    if abs(value) > .5 and actual * value < -.1:
                        raise RuntimeError(f"opposing torque feedback at joint {m}")
                    measured[m-1].append(actual)
                    requested[m-1].append(value)
                peak[m-1]=max(peak[m-1],abs(value))
                if time.monotonic() >= slot:
                    raise RuntimeError("command dispatch exceeded period")
                dev.send_can(0,m,torque_frame(value,limits[m][2]))
                last_command[m-1] = value
            count+=1
        from statistics import median
        if all(measured):
            print("plateau Nm command / feedback", [(round(median(a),3), round(median(b),3)) for a,b in zip(requested, measured)], flush=True)
        print("incomplete periods", cycle.total_missed, "completed",count,"cycles, peak command Nm",peak,"max displacement rad",displacement,flush=True)
    finally:
        errors=[]
        for m in reversed(armed):
            try: dev.send_can(0,m,b'\xff'*7+b'\xfd')
            except Exception as e: errors.append(str(e))
        time.sleep(.03)
        for m,(mode,timeout) in saved.items():
            try:
                if m in armed and query(dev,replies,m,True)[1][0] >> 4 == 13:
                    dev.send_can(0,m,b'\xff'*7+b'\xfb')
                    dev.send_can(0,m,b'\xff'*7+b'\xfd')
                    time.sleep(.02)
                disabled(dev,replies,m)
                set_register(dev,replies,m,10,mode)
                set_register(dev,replies,m,9,timeout)
                disabled(dev,replies,m)
            except Exception as e: errors.append(str(e))
        with report.open("x", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("host_time","joint","device_stamp","raw","position","velocity","feedback_torque","previous_command"))
            writer.writerows(samples)
        print("feedback log", report, flush=True)
        if errors: raise RuntimeError(f"shutdown/readback incomplete: {errors}")
        print("all touched drives disabled; mode and timeout restored",flush=True)


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--supported-arm-pulse", action="store_true",required=True)
    parser.add_argument("urdf",type=Path)
    parser.add_argument("--stage", type=int, choices=(10, 25, 50, 100), default=10)
    parser.add_argument("--console-supervised", action="store_true")
    args = parser.parse_args()
    model = ArmModel(args.urdf)
    with DmCanContext(str(SDK_DIR/"libdmcan.so")) as ctx:
        if ctx.find_devices(dmcan_device_type.USB2CANFD_S)!=1: raise RuntimeError("expected one adapter")
        dev=ctx.get_device(0)
        dev.set_uart_auto_open(False)
        dev.open()
        try: check(dev,lambda device,replies:pulse(device,replies,model,args.stage,args.console_supervised))
        finally: dev.close()
