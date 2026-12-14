#!/usr/bin/env python3
"""bin_rate_check.py -- per-second data-rate and continuity analyzer for
SensorSDK .bin capture files.

Usage:
    python helper/bin_rate_check.py <file.bin> [more.bin ...] [--tail1]

Multiple files are treated as one continuous session (e.g. the per-segment
bins produced by stream restarts / reconnects) and are replayed in the order
given. --tail1 selects the 1-byte CRC8 concat-frame tail used by the legacy
concat path (the default is the 2-byte CRC16 tail used by new devices; CRC
itself is not validated -- rate analysis does not need it, and a stream
hitting its exact nominal rate in the clean seconds is the sync check).

Output sections:
    1. CONFIG record summaries (stream geometry used for the rate math)
    2. EVENT / CMD_SEND / CMD_RECV timeline (align with the profile log)
    3. Per-second package counts per packet type
    4. Per-second samples/s with LOW markers against the nominal rate
    5. Package-index continuity summary per type (new/repeat/lost/reset)
    6. DATA record arrival gaps > 200 ms

See helper/BIN_ANALYSIS.md for the file format and the analysis methodology.
"""
import struct
import sys
import os
import datetime
import collections

# Bin record types (src/BinRecorder.h)
REC_CONFIG = 0x01
REC_DATA = 0x02
REC_HEADER = 0x03
REC_CMD_SEND = 0x04
REC_CMD_RECV = 0x05
REC_EVENT = 0x06

# Inner data-packet type byte (payload[0] & 0x7F) -> name
# (SensorData::Type in include/SensorData.hpp)
TYPE_NAMES = {
    1: "ACC", 2: "GYRO", 4: "EULER", 5: "QUAT", 7: "GEST", 8: "EMG",
    13: "MAG", 16: "EEG", 17: "ECG", 18: "IMPE", 19: "IMU", 20: "ADS",
    21: "BRTH", 22: "IMPE_EXT", 23: "SPO2", 24: "PPG",
}

# Inner packet type -> bin stream-config slot index
# (binSlotFromSensorDataType in src/BinRecorder.cpp; the IMU compound packet
# follows the ACC slot's geometry)
TYPE_TO_SLOT = {
    16: 0, 17: 1, 1: 2, 19: 2, 2: 3, 21: 4, 8: 5, 13: 6,
    5: 7, 24: 8, 23: 9, 4: 10, 18: 12, 22: 12, 7: 13,
}

# Command / response codes (src/SensorCmds.h)
CMD_NAMES = {
    0x00: "GET_PROTOCOL_VERSION", 0x01: "GET_FEATURE_MAP",
    0x02: "GET_DEVICE_NAME", 0x03: "GET_MODEL_NUMBER",
    0x04: "GET_SERIAL_NUMBER", 0x05: "GET_HW_REVISION",
    0x06: "GET_FW_REVISION", 0x08: "GET_BATTERY_LEVEL",
    0x0A: "GET_BOOTLOADER_VERSION",
    0x1D: "POWEROFF", 0x1E: "SWITCH_TO_OAD", 0x1F: "SYSTEM_RESET",
    0x20: "SWITCH_SERVICE", 0x26: "PACKAGE_ID_CONTROL",
    0x30: "GET_ACC_CAP", 0x31: "SET_ACC_CONFIG",
    0x32: "GET_GYRO_CAP", 0x33: "SET_GYRO_CONFIG",
    0x36: "GET_EULER_CAP", 0x37: "SET_EULER_CONFIG",
    0x38: "GET_QUAT_CAP", 0x39: "SET_QUAT_CONFIG",
    0x3C: "GET_GEST_CAP", 0x3D: "SET_GEST_CONFIG",
    0x3E: "GET_EMG_CAP", 0x3F: "SET_EMG_CONFIG", 0x46: "GET_EMG_CONFIG",
    0x4F: "SET_DATA_NOTIF_SWITCH",
    0x85: "SET_FUNCTION_SWITCH",
    0xA0: "GET_EEG_CONFIG", 0xA1: "SET_EEG_CONFIG",
    0xA2: "GET_ECG_CONFIG", 0xA3: "SET_ECG_CONFIG",
    0xA4: "GET_IMPE_CONFIG", 0xA5: "SET_IMPE_CONFIG",
    0xA6: "GET_EEG_CAP", 0xA7: "GET_ECG_CAP", 0xA8: "GET_IMPE_CAP",
    0xA9: "GET_FILTER_SWITCH", 0xAA: "SET_FILTER_SWITCH",
    0xAB: "GET_IMU_CAP", 0xAC: "GET_IMU_CONFIG", 0xAD: "SET_IMU_CONFIG",
    0xB3: "GET_BRT_CONFIG", 0xB5: "GET_PPG_CAP",
    0xB6: "GET_PPG_CONFIG", 0xB7: "SET_PPG_CONFIG",
}

# Response status codes (src/SensorCmds.h RSP_CODE_*)
RSP_NAMES = {
    0x00: "SUCCESS", 0x01: "NOT_SUPPORT", 0x02: "BAD_PARAM",
    0x03: "FAILED", 0x04: "TIMEOUT", 0xFF: "PARTIAL",
}

# Bin stream-config slot order (Python SensorDataType order; slot 11 is
# unused by the C++ SDK)
SLOT_NAMES = ["EEG", "ECG", "ACC", "GYRO", "BRTH", "EMG", "MAG", "QUAT",
              "PPG", "SPO2", "EULER", "slot11", "IMPE", "GEST"]

GAP_MARK_MS = 200


def walk_records(path):
    """Yield (type, ts_ms, payload) for each record; stops at the first
    malformed frame (mirrors readBinFile in src/BinRecorder.cpp)."""
    with open(path, "rb") as f:
        buf = f.read()
    off = 0
    n = len(buf)
    while off + 13 <= n:
        rtype = buf[off]
        ts = struct.unpack_from("<Q", buf, off + 1)[0]
        ln = struct.unpack_from("<I", buf, off + 9)[0]
        if ln > 64 * 1024 * 1024 or off + 13 + ln > n:
            break
        yield rtype, ts, buf[off + 13: off + 13 + ln]
        off += 13 + ln


def fmt_ts(ts_ms):
    d = datetime.datetime.fromtimestamp(ts_ms / 1000.0)
    return d.strftime("%H:%M:%S") + ".%03d" % (ts_ms % 1000)


def fmt_hms(sec_epoch):
    return datetime.datetime.fromtimestamp(sec_epoch).strftime("%H:%M:%S")


class StreamCfg:
    __slots__ = ("sampleRate", "channelCount", "packageIndexLength",
                 "resolutionBits", "packageSampleCount")

    def samples_per_frame(self, inner_len, ptype):
        """Sample count of one inner data packet, or None when unknown."""
        if ptype == 19:
            # IMU compound frame: packageSampleCount samples per segment
            return self.packageSampleCount or None
        if ptype in (18, 22):
            return 1  # one impedance broadcast per packet
        rb = self.resolutionBits
        if rb not in (8, 16, 24, 32) or self.channelCount == 0:
            return None
        body = inner_len - 1 - self.packageIndexLength
        bps = self.channelCount * (rb // 8)
        return body // bps if bps > 0 else None


def parse_config(payload):
    """CONFIG record payload -> (meta str, {slot: StreamCfg})."""
    # BIN_CONFIG_MAGIC 'BCFG' little endian (src/BinRecorder.cpp)
    if len(payload) < 88 or struct.unpack_from("<I", payload, 0)[0] != 0x47464342:
        return None, {}
    version = struct.unpack_from("<I", payload, 4)[0]
    mac = payload[8:26].split(b"\0")[0].decode("ascii", "replace")
    name = payload[56:88].split(b"\0")[0].decode("ascii", "replace")
    meta = "v%d mac=%s name=%s universal=%d newEmg=%d qat6=%d" % (
        version, mac, name, payload[26], payload[27], payload[28])
    cfg = {}
    cfg_base = 288  # BIN_HEADER_SIZE(88) + BIN_DEVICE_INFO_SIZE(200)
    for i in range(14):
        off = cfg_base + i * 48
        if off + 48 > len(payload):
            break
        c = StreamCfg()
        c.sampleRate = struct.unpack_from("<d", payload, off)[0]
        c.channelCount = payload[off + 29]
        c.packageIndexLength = payload[off + 30]
        c.resolutionBits = payload[off + 31]
        c.packageSampleCount = struct.unpack_from("<H", payload, off + 36)[0]
        if c.packageSampleCount == 0 or c.channelCount == 0:
            continue
        cfg[i] = c
    return meta, cfg


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    tail = 1 if "--tail1" in sys.argv else 2
    if not args:
        print(__doc__)
        return 1

    configs = []          # (ts, meta, {slot: StreamCfg})
    timeline = []         # (ts, text) events and commands
    data_records = []     # (ts, payload)
    for path in args:
        if not os.path.exists(path):
            print("missing file:", path)
            return 1
        for rtype, ts, payload in walk_records(path):
            if rtype == REC_CONFIG:
                meta, cfg = parse_config(payload)
                if meta:
                    configs.append((ts, meta, cfg))
            elif rtype == REC_DATA:
                data_records.append((ts, payload))
            elif rtype == REC_EVENT:
                timeline.append((ts, "EVENT " + payload.decode("utf-8", "replace")))
            elif rtype == REC_CMD_SEND and payload:
                code = payload[0]
                timeline.append((ts, "CMD_SEND 0x%02X %s" % (
                    code, CMD_NAMES.get(code, ""))))
            elif rtype == REC_CMD_RECV and len(payload) >= 2:
                # response frame: [status][cmd code][...]; status 0xFF = partial
                status, code = payload[0], payload[1]
                timeline.append((ts, "CMD_RECV 0x%02X %s -> %s" % (
                    code, CMD_NAMES.get(code, ""), RSP_NAMES.get(status, "0x%02X" % status))))

    print("== CONFIG records ==")
    for ts, meta, cfg in configs:
        print("%s %s" % (fmt_ts(ts), meta))
        for slot in sorted(cfg):
            c = cfg[slot]
            print("    slot %-6s fs=%.1fHz ch=%d idxLen=%d res=%d pkgSamples=%d" % (
                SLOT_NAMES[slot], c.sampleRate, c.channelCount,
                c.packageIndexLength, c.resolutionBits, c.packageSampleCount))
    print()
    print("== event / command timeline ==")
    for ts, text in timeline:
        print("%s %s" % (fmt_ts(ts), text))
    print()

    # Reassemble 0x55 concat frames across DATA records.
    concat = bytearray()
    frames = []  # (ts, type, inner)
    for ts, payload in data_records:
        concat += payload
        i = 0
        while i + 1 < len(concat):
            if concat[i] != 0x55:
                i += 1
                continue
            n = concat[i + 1]
            if n < 2:
                i += 1
                continue
            end = i + 2 + n + tail
            if end > len(concat):
                break  # incomplete frame, wait for the next notification
            inner = concat[i + 2: i + 2 + n]
            if inner:
                frames.append((ts, inner[0] & 0x7F, bytes(inner)))
            i = end
        concat = concat[i:]

    types = sorted({t for _, t, _ in frames})
    latest_cfg = configs[-1][2] if configs else {}

    # Per-second package / sample counts.
    per_sec = collections.defaultdict(lambda: collections.defaultdict(lambda: [0, 0]))
    for ts, t, inner in frames:
        sec = ts // 1000
        slot = TYPE_TO_SLOT.get(t)
        c = latest_cfg.get(slot) if slot is not None else None
        samples = c.samples_per_frame(len(inner), t) if c else None
        e = per_sec[sec][t]
        e[0] += 1
        if samples:
            e[1] += samples

    print("== per-second package counts ==")
    hdr = "sec        " + " ".join("%8s" % TYPE_NAMES.get(t, str(t)) for t in types)
    print(hdr)
    for sec in sorted(per_sec):
        row = [per_sec[sec].get(t, [0, 0])[0] for t in types]
        print("%s  %s" % (fmt_hms(sec), " ".join("%8d" % v for v in row)))
    print()

    print("== per-second samples/s (LOW = <90% of nominal) ==")
    print(hdr)
    for sec in sorted(per_sec):
        cells = []
        for t in types:
            pkg, samples = per_sec[sec].get(t, [0, 0])
            slot = TYPE_TO_SLOT.get(t)
            c = latest_cfg.get(slot) if slot is not None else None
            # impedance packets are 1 Hz regardless of the config slot's fs
            nominal = 1.0 if t in (18, 22) else (c.sampleRate if c and c.sampleRate > 0 else 0)
            shown = samples if samples else pkg
            mark = ""
            if nominal > 0 and pkg > 0 and shown < nominal * 0.9:
                mark = "L"
            cells.append("%7d%s" % (shown, mark))
        print("%s  %s" % (fmt_hms(sec), " ".join("%8s" % c for c in cells)))
    print()

    # Package-index continuity per type.
    print("== package-index continuity ==")
    for t in types:
        slot = TYPE_TO_SLOT.get(t)
        c = latest_cfg.get(slot) if slot is not None else None
        idx_len = c.packageIndexLength if c else 2
        if idx_len < 1 or idx_len > 4:
            idx_len = 2
        mod = 1 << (8 * idx_len)
        prev = None
        new = repeats = lost = resets = 0
        reset_ts = []
        for ts, tt, inner in frames:
            if tt != t or len(inner) < 1 + idx_len:
                continue
            idx = int.from_bytes(inner[1:1 + idx_len], "little")
            if prev is not None:
                diff = (idx - prev) % mod
                if diff == 0:
                    repeats += 1
                elif diff < mod // 2:
                    new += 1
                    if diff > 1:
                        lost += diff - 1
                else:
                    resets += 1  # backward jump: stream restart / renumbering
                    reset_ts.append(ts)
            prev = idx
        print("%-8s new=%d repeats=%d lost-by-index=%d index-resets=%d%s" % (
            TYPE_NAMES.get(t, str(t)), new, repeats, lost, resets,
            "".join(" at " + fmt_ts(x) for x in reset_ts[:5])))
    print()

    # DATA record arrival gaps.
    print("== DATA arrival gaps > %d ms ==" % GAP_MARK_MS)
    prev_ts = None
    for ts, _ in data_records:
        if prev_ts is not None and ts - prev_ts > GAP_MARK_MS:
            print("  %s  +%d ms" % (fmt_ts(prev_ts), ts - prev_ts))
        prev_ts = ts
    return 0


if __name__ == "__main__":
    sys.exit(main())
