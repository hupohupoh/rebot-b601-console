"""B601-DM gravity and MIT frame validation with live DM 2.1 feedback (no actuation)."""
import argparse
import math
import struct
import time
from pathlib import Path
from xml.etree import ElementTree

import numpy as np

from native_feedback_cycle import FeedbackCycle, PERIOD, wait_slot
from check_dm_can import SDK_DIR, DmCanContext, check, dmcan_device_type, query


def vector(element, key):
    return np.fromstring(element.attrib[key], sep=" ")


def rotation(axis, angle):
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)


class ArmModel:
    """Sum gravity moments about the six joint axes; finger coordinates fixed at zero."""
    def __init__(self, path):
        root = ElementTree.parse(path)
        self.links = {}
        for link in root.findall("link"):
            inertial = link.find("inertial")
            if inertial is not None:
                self.links[link.get("name")] = (float(inertial.find("mass").get("value")),
                                                vector(inertial.find("origin"), "xyz"))
        self.edges = []
        for joint in root.findall("joint"):
            origin = joint.find("origin")
            roll, pitch, yaw = vector(origin, "rpy")
            x, y, z = np.eye(3)
            orient = rotation(z, yaw) @ rotation(y, pitch) @ rotation(x, roll)
            name = joint.get("name")
            index = [f"joint{i}" for i in range(1, 7)].index(name) if joint.get("type") == "revolute" else None
            axis = vector(joint.find("axis"), "xyz") if index is not None else None
            self.edges.append((joint.find("parent").get("link"), joint.find("child").get("link"),
                               vector(origin, "xyz"), orient, index, axis))

    def gravity(self, q):
        poses = {"base_link": (np.eye(3), np.zeros(3), [])}
        tau = np.zeros(6)
        for parent, child, xyz, orient, index, axis in self.edges:
            r, p, axes = poses[parent]
            p, r = p + r @ xyz, r @ orient
            if index is not None:
                axes = axes + [(index, p, r @ axis)]
                r = r @ rotation(axis, q[index])
            poses[child] = r, p, axes
            if child in self.links:
                mass, com = self.links[child]
                center = p + r @ com
                for i, pivot, direction in axes:
                    arm = center - pivot
                    tau[i] += mass * 9.81 * (direction[0] * arm[1] - direction[1] * arm[0])
        return tau


def register_float(device, replies, motor, rid):
    value = query(device, replies, motor, False, rid)
    return struct.unpack("<f", struct.pack("<I", value))[0] if rid != 21 else value


def field(value, low, high, bits):
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError("MIT field outside motor mapping range")
    return int((value - low) * ((1 << bits) - 1) / (high - low))


def mit_frame(q, tau, ranges):
    pmax, vmax, tmax = ranges
    fields = [(field(q, -pmax, pmax, 16), 16), (field(0, -vmax, vmax, 12), 12),
              (field(1.5, 0, 500, 12), 12), (field(1, 0, 5, 12), 12),
              (field(tau, -tmax, tmax, 12), 12)]
    word = 0
    for value, bits in fields:
        word = (word << bits) | value
    return word.to_bytes(8, "big")


def run(model, cycles):
    def sample(device, replies):
        motors = range(1, 8)
        ranges = []
        for motor in motors:
            ranges.append([register_float(device, replies, motor, rid) for rid in (21, 22, 23)])
            print("motor", motor, "mode", query(device, replies, motor, False, 10),
                  "timeout register", query(device, replies, motor, False, 9), "mapping", ranges[-1], flush=True)
        sampler = FeedbackCycle(range(1, 7))
        started = time.monotonic()
        elapsed_ms = []
        delays_ms = {motor: [] for motor in sampler.motors}
        peak = np.zeros(6)
        for index in range(cycles):
            slot = started + index * PERIOD
            wait_slot(slot)
            packets = sampler.read(device, replies, slot, 0)
            if packets is None:
                continue
            angles = []
            for motor, (stamp, raw, rx) in sorted(packets.items()):
                delays_ms[motor].append((rx - slot) * 1000)
                angles.append(ranges[motor-1][0] * (2 * int.from_bytes(raw[1:3], "big") / 65535 - 1))
            tau = model.gravity(angles)
            for i in range(6):
                mit_frame(angles[i], tau[i], ranges[i])
            peak = np.maximum(peak, abs(tau))
            elapsed_ms.append((time.monotonic() - slot) * 1000)
        print("complete periods", len(elapsed_ms), "incomplete", sampler.total_missed)
        for motor, values in delays_ms.items():
            print("J", motor, "slot-to-feedback ms p50/p99/max", np.percentile(values, [50, 99, 100]).round(3))
        print("work ms p50/p99/max", np.percentile(elapsed_ms, [50, 99, 100]).round(3),
              "peak model Nm", peak.round(3))
        if max(elapsed_ms) >= 1000 * PERIOD:
            raise RuntimeError("shadow work exceeded period")
    with DmCanContext(str(SDK_DIR / "libdmcan.so")) as ctx:
        if ctx.find_devices(dmcan_device_type.USB2CANFD_S) != 1:
            raise RuntimeError("expected one DM-USB2CANFD-S")
        dev = ctx.get_device(0)
        dev.set_uart_auto_open(False)
        dev.open()
        try:
            check(dev, sample)
        finally:
            dev.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    args = parser.parse_args()
    run(ArmModel(args.urdf), 100)
