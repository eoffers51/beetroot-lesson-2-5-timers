"""Find the WS2812 data frames on one logic-analyzer channel and time the fan cycle.

Usage: python ws2812_frames.py <capture.sr> [--channel D0] [--period-s 8] [--on-s 2]
       [--tol-ms 5] [--la <path to la.py>]

A frame is a burst of pulses separated from the next by more than GAP_US of low
level. Each high pulse is one bit: the led_strip driver (espressif/led_strip
3.1.1, src/led_strip_rmt_dev.c:211-217) sends 300 ns high for a 0 and 900 ns
high for a 1, so a pulse longer than ONE_THRESHOLD_NS is a 1. The bits are
decoded as G, R, B bytes (WS2812 order, LED_STRIP_COLOR_COMPONENT_FMT_GRB).
A frame with any colour byte above zero is "ON", an all-zero frame is "OFF".

Reads the .sr file with SrCapture from the workspace's la.py (standard library only).
"""
import argparse
import importlib.util
import os
import statistics
import sys

GAP_US = 50.0            # far longer than one bit (1.2-1.5 us), far shorter than the 280 us reset
ONE_THRESHOLD_NS = 600   # midway between the driver's 300 ns and 900 ns high times
BITS_PER_LED = 24


def load_la(path):
    spec = importlib.util.spec_from_file_location("la", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def frames_of(cap, channel):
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
                    "state": None if grb is None else ("ON" if any(grb) else "OFF")})
    return out


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("capture")
    ap.add_argument("--channel", default="D0")
    ap.add_argument("--period-s", type=float, default=8.0)
    ap.add_argument("--on-s", type=float, default=2.0)
    ap.add_argument("--tol-ms", type=float, default=5.0)
    ap.add_argument("--la", default=os.path.join(here, "..", "..", "..", "..", "..",
                                                 "plugins", "bench", "skills", "logic-analyzer", "scripts", "la.py"))
    a = ap.parse_args()
    la = load_la(os.path.abspath(a.la))
    cap = la.SrCapture(a.capture)
    print(f"CAPTURE: {a.capture}  rate {cap.rate / 1e6:g} MHz  resolution {1e6 / cap.rate:g} us  "
          f"length {cap.nsamples / cap.rate:.3f} s")
    fr = frames_of(cap, a.channel)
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
