"""Find the WS2812 data frames on one logic-analyzer channel and time the fan cycle.

Usage: python ws2812_frames.py <capture.sr> [--channel D0] [--period-s 8] [--on-s 2]
       [--tol-ms 5] [--on-grb 0,0,32] [--off-grb 0,0,0]

A frame is a burst of pulses separated from the next by more than GAP_US of low
level. Each high pulse is one bit: the led_strip driver (espressif/led_strip
3.1.1, src/led_strip_rmt_dev.c:211-217) sends 300 ns high for a 0 and 900 ns
high for a 1, so a pulse longer than ONE_THRESHOLD_NS is a 1. The bits are
decoded as G, R, B bytes (WS2812 order, LED_STRIP_COLOR_COMPONENT_FMT_GRB).
A frame with the --on-grb colour is "ON", one with the --off-grb colour is
"OFF" (default all zero, as in T02; T04 uses a dim green waiting colour), any
other colour is "OTHER" (for example the T04 fault colour).

Reads the sigrok session file (.sr, a zip with "metadata" and "logic-1-N"
sample chunks) by itself; standard library only.
"""
import argparse
import configparser
import re
import statistics
import sys
import zipfile

GAP_US = 50.0            # far longer than one bit (1.2-1.5 us), far shorter than the 280 us reset
ONE_THRESHOLD_NS = 600   # midway between the driver's 300 ns and 900 ns high times
BITS_PER_LED = 24


class SrCapture:
    """Minimal reader of a sigrok .sr file: sample rate, channel names, samples."""

    def __init__(self, path):
        with zipfile.ZipFile(path) as z:
            meta = configparser.ConfigParser(interpolation=None)
            meta.read_string(z.read("metadata").decode("utf-8"))
            dev = meta["device 1"]
            m = re.fullmatch(r"([\d.]+)\s*([kKMG]?)Hz", dev.get("samplerate", "0 Hz").strip())
            mult = {"": 1, "k": 1e3, "K": 1e3, "M": 1e6, "G": 1e9}[m.group(2)] if m else 0
            self.rate = int(float(m.group(1)) * mult) if m else 0
            self.unitsize = int(dev.get("unitsize", "1"))
            self.channels = {int(k[5:]) - 1: v for k, v in dev.items() if re.fullmatch(r"probe\d+", k)}
            base = dev.get("capturefile", "logic-1")
            names = [n for n in z.namelist() if n == base or n.startswith(base + "-")]
            names.sort(key=lambda n: int(n[len(base):].lstrip("-") or 0))
            self.data = b"".join(z.read(n) for n in names)
        self.nsamples = len(self.data) // self.unitsize

    def levels_and_edges(self, name):
        """(initial level, [(sample, new level), ...]) for one channel."""
        bit = next((b for b, n in self.channels.items() if n.lower() == name.lower()), None)
        if bit is None:
            raise KeyError(f"channel {name!r} not in capture")
        lane = self.data[bit // 8::self.unitsize] if self.unitsize > 1 else self.data
        one = lane.translate(bytes(((i >> (bit % 8)) & 1) for i in range(256)))
        runs = list(re.finditer(rb"\x00+|\x01+", one))
        first = one[runs[0].start()] if runs else 0
        return first, [(r.start(), one[r.start()]) for r in runs[1:]]


def frames_of(cap, channel, on_grb=(0, 0, 32), off_grb=(0, 0, 0)):
    first, edges = cap.levels_and_edges(channel)
    rate = cap.rate
    pulses = []                          # (rise sample, high length in samples)
    rise = 0 if first == 1 else None
    for sample, lvl in edges:
        if lvl == 1:
            rise = sample
        elif rise is not None:
            pulses.append((rise, sample - rise))
            rise = None
    gap = GAP_US * 1e-6 * rate
    frames, cur = [], []
    for p in pulses:
        if cur and p[0] - (cur[-1][0] + cur[-1][1]) > gap:
            frames.append(cur)
            cur = []
        cur.append(p)
    if cur:
        frames.append(cur)
    out = []
    for f in frames:
        bits = [1 if n / rate * 1e9 > ONE_THRESHOLD_NS else 0 for _, n in f]
        start_s = f[0][0] / rate
        length_us = (f[-1][0] + f[-1][1] - f[0][0]) / rate * 1e6
        grb = None
        if len(bits) == BITS_PER_LED:
            grb = [int("".join(map(str, bits[i:i + 8])), 2) for i in (0, 8, 16)]
        out.append({"t_s": start_s, "len_us": length_us, "bits": len(bits), "grb": grb,
                    "state": None if grb is None else
                    ("ON" if tuple(grb) == on_grb else "OFF" if tuple(grb) == off_grb else "OTHER")})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("capture")
    ap.add_argument("--channel", default="D0")
    ap.add_argument("--period-s", type=float, default=8.0)
    ap.add_argument("--on-s", type=float, default=2.0)
    ap.add_argument("--tol-ms", type=float, default=5.0)
    ap.add_argument("--on-grb", default="0,0,32", help="G,R,B of the fan-running colour")
    ap.add_argument("--off-grb", default="0,0,0", help="G,R,B of the fan-stopped colour")
    a = ap.parse_args()
    cap = SrCapture(a.capture)
    print(f"CAPTURE: {a.capture}  rate {cap.rate / 1e6:g} MHz  resolution {1e6 / cap.rate:g} us  "
          f"length {cap.nsamples / cap.rate:.3f} s")
    on_grb = tuple(int(x) for x in a.on_grb.split(","))
    off_grb = tuple(int(x) for x in a.off_grb.split(","))
    fr = frames_of(cap, a.channel, on_grb, off_grb)
    print(f"FRAMES: {len(fr)}")
    print(f"{'#':>3} {'t s':>12} {'state':>5} {'bits':>4} {'G,R,B':>12} {'len us':>8}")
    for i, f in enumerate(fr):
        grb = "-" if f["grb"] is None else ",".join(map(str, f["grb"]))
        print(f"{i:>3} {f['t_s']:>12.6f} {str(f['state']):>5} {f['bits']:>4} {grb:>12} {f['len_us']:>8.2f}")
    on = [f["t_s"] for f in fr if f["state"] == "ON"]
    periods = [b - a_ for a_, b in zip(on, on[1:])]
    ons = []
    for f, g in zip(fr, fr[1:]):
        if f["state"] == "ON" and g["state"] == "OFF":
            ons.append(g["t_s"] - f["t_s"])
    tol = a.tol_ms / 1000.0

    def report(name, vals, nominal):
        if not vals:
            print(f"{name}: no values")
            return
        err = [v - nominal for v in vals]
        ok = all(abs(e) <= tol for e in err)
        print(f"{name}: n={len(vals)}  mean {statistics.mean(vals):.6f} s  min {min(vals):.6f}  "
              f"max {max(vals):.6f}  max |error| {max(abs(e) for e in err) * 1e3:.3f} ms  "
              f"(nominal {nominal:g} s, tol ±{a.tol_ms:g} ms) -> {'PASS' if ok else 'FAIL'}")

    report("PERIOD (ON frame to ON frame)", periods, a.period_s)
    report("ON TIME (ON frame to OFF frame)", ons, a.on_s)
    lens = [f["len_us"] for f in fr if f["grb"] is not None]
    if lens:
        print(f"FRAME LENGTH: n={len(lens)}  min {min(lens):.2f} us  max {max(lens):.2f} us  "
              f"(first rise to last fall, resolution {1e6 / cap.rate:g} us)")
    bad = [i for i, f in enumerate(fr) if f["grb"] is None]
    if bad:
        print(f"ANOMALIES: frames without {BITS_PER_LED} bits: {bad}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
