#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Measure how evenly an FM-1 follows an external MIDI clock, from its own audio.

The computer is the master: it sends Start and 24 pulses a beat over USB-MIDI, timed by a busy-wait on the
performance counter (each pulse can be made late by a random 0..J ms, as a DAW or a USB hub would). The FM-1 plays
a 1/16 rim on track 1 with every other track muted; its master output is recorded through its own USB audio
("Linea (Felucca)"), so what is measured is what is heard, sample for sample. The steps' onsets are fitted to a
straight grid; the residuals are the timing error (the audio and the computer's clocks never meet: only the
evenness of the steps is measured, not their latency).

  fm1_timing.py setup                      CLOCK USB, T1 a 1/16 rim on all 16 steps, T2..T6 muted, MENU > USB LEVEL
                                           FIXED (changes the device: fm1_backup.py backup first, restore after, and
                                           set USB LEVEL back by hand)
  fm1_timing.py run [--bpm 120] [--jitter 0] [--seconds 20] [--tag NAME]
  fm1_timing.py analyze FILE.wav [--bpm 120]

Results: build/timing/*.wav and a line per run in build/timing/results.tsv. Needs mido, python-rtmidi, sounddevice,
numpy. Written against JIANT V10.9.27's editor protocol (track 1 a DRUM track, MENU id 10 USB LEVEL).
"""
import argparse
import multiprocessing as mp
import random
import sys
import time
import wave
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fm1_backup as fb  # noqa: E402

OUT = Path("build/timing")
RIM = 1 << 6                              # DRUM lane 6 (RIM): a short click


def v14(n):
    n += 8192
    return [n & 127, n >> 7]


# ------------------------------------------------------------------ setup ---

def setup():
    dev, s, ver = fb.connect(None)
    try:
        dev.link.out.send(dev.link.mido.Message("stop"))   # (edits are refused while playing)
        time.sleep(0.2)
        r = s.request(27, [], timeout=1.5)
        ntrk = r[1]
        if r[2] != 10:
            raise fb.BackupError("track 1 is not DRUM: set it up by hand")
        for t in range(1, ntrk):           # T2..: muted, their level kept
            lo, hi = r[2 + 6 * t + 2], r[2 + 6 * t + 3]
            s.request(28, [t, lo, hi, 1], timeout=1.5)
        s.request(28, [0, *v14(110), 0], timeout=1.5)
        for pid, val in ((29, 16), (30, 2), (31, 0), (17, 0)):   # LEN 16, DIV 1/16, SWING 0, ARP off
            s.request(31, [0, pid, *v14(val)], timeout=1.5)
        for i in range(16):                # NOTE, no notes, vel 100, the RIM lane, chance 100, ratchet 1
            a = s.request(30, [0, i, 0, 0, 0, 0, 0, 0, 0, 100, RIM & 127, 0, 0, 100, 1], timeout=1.5)
            if a[1] != i:
                raise fb.BackupError(f"step {i} not taken")
        s.request(3, [1, 1, *v14(0)], timeout=1.5)            # global SWING 0
        a = s.request(3, [1, 2, *v14(1)], timeout=1.5)        # CLOCK: USB
        s.request(73, [10, *v14(1)], timeout=2.0)              # MENU > USB LEVEL: FIXED (MASTER may be silent)
        print(f"set up: CLOCK {(a[2] | a[3] << 7) - 8192} (1 = USB), T1 1/16 RIM, T2..T{ntrk} muted, USB LEVEL FIXED")
    finally:
        dev.link.close()


# ------------------------------------------------------------- recording ---

def find_input():
    import sounddevice as sd
    best = None
    for i, d in enumerate(sd.query_devices()):
        if d["max_input_channels"] > 0 and "felucca" in d["name"].lower():
            api = sd.query_hostapis(d["hostapi"])["name"]
            rank = {"Windows WASAPI": 0, "Windows DirectSound": 1, "MME": 2}.get(api, 3)
            if best is None or rank < best[0]:
                best = (rank, i, d["name"], api, int(d["default_samplerate"]))
    if not best:
        raise SystemExit("no 'Felucca' audio input: is USB audio on (MENU > USB)?")
    return best[1:]


def recorder(path, seconds, ready):
    import numpy as np
    import sounddevice as sd
    idx, name, api, sr = find_input()
    ready.put((name, api, sr))
    data = sd.rec(int(seconds * sr), samplerate=sr, channels=2, dtype="int16", device=idx, blocking=True)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(sr)
        w.writeframes(np.ascontiguousarray(data).tobytes())


# ----------------------------------------------------------------- clock ---

def send_clock(port_name, bpm, jitter_ms, seconds, seed):
    import mido
    rnd = random.Random(seed)
    per = 60.0 / (bpm * 24.0)
    n = int(seconds / per)
    late = []
    with mido.open_output(port_name) as out:
        start = mido.Message("start")
        clock = mido.Message("clock")
        stop = mido.Message("stop")
        t0 = time.perf_counter() + 0.3
        while time.perf_counter() < t0:
            pass
        out.send(start)
        for i in range(n):
            due = t0 + 0.005 + i * per + (rnd.uniform(0, jitter_ms) / 1000.0 if jitter_ms else 0.0)
            while (left := due - time.perf_counter()) > 0.002:
                time.sleep(0.001)
            while time.perf_counter() < due:
                pass
            out.send(clock)
            late.append((time.perf_counter() - (t0 + 0.005 + i * per)) * 1000.0)
        out.send(stop)
    return late


def fm1_out_port():
    import mido
    for n in mido.get_output_names():
        if fb.fi.PORT_RE.search(n):
            return n
    raise SystemExit(f"no FM-1 MIDI output among {mido.get_output_names()}")


# -------------------------------------------------------------- analysis ---

def onsets(x, sr, gap_ms=50.0):
    import numpy as np
    a = np.abs(x.astype(np.float64))
    peak = np.percentile(a, 99.9)
    if peak <= 0:
        return np.array([])
    thr, quiet = 0.25 * peak, 0.05 * peak
    gap = int(gap_ms * sr / 1000)
    out, last_loud = [], -10 ** 9
    above = np.flatnonzero(a > thr)
    for i in above:
        if i - last_loud > gap and a[max(0, i - gap):i].max(initial=0) < thr:
            j = i                          # back to where it left the floor: the onset
            while j > 0 and a[j - 1] > quiet and i - j < sr // 500:
                j -= 1
            out.append(j)
        last_loud = i
    return np.array(out, dtype=np.float64)


def analyze(path, bpm, skip_beats=2):
    import numpy as np
    with wave.open(str(path), "rb") as w:
        sr = w.getframerate()
        x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).reshape(-1, w.getnchannels())
    t = onsets(x.mean(axis=1), sr)
    step = sr * 60.0 / bpm / 4.0
    if len(t) < 16:
        return None
    k = np.round((t - t[0]) / step)
    keep = k >= skip_beats * 4
    t, k = t[keep], k[keep]
    a, b = np.polyfit(k, t, 1)
    res = (t - (a * k + b)) * 1000.0 / sr               # ms off the best straight grid
    ioi = np.diff(t)[np.diff(k) == 1] * 1000.0 / sr
    missing = int(k[-1] - k[0] + 1 - len(k))
    return {"n": len(t), "missing": missing, "bpm_fit": 60.0 * sr / (a * 4.0),
            "res_std": float(res.std()), "res_pp": float(res.max() - res.min()), "res_max": float(np.abs(res).max()),
            "ioi_mean": float(ioi.mean()), "ioi_std": float(ioi.std()), "ioi_min": float(ioi.min()),
            "ioi_max": float(ioi.max()), "sr": sr}


def report(r, bpm):
    ideal = 60000.0 / bpm / 4.0
    return (f"{r['n']} steps ({r['missing']} missing), tempo {r['bpm_fit']:.3f} BPM; off the grid: std {r['res_std']:.2f} ms, "
            f"peak-to-peak {r['res_pp']:.2f} ms, worst {r['res_max']:.2f} ms; 1/16 intervals {r['ioi_mean']:.2f} ms "
            f"(ideal {ideal:.2f}) std {r['ioi_std']:.2f}, {r['ioi_min']:.2f}..{r['ioi_max']:.2f}")


def run(bpm, jitter, seconds, tag, seed):
    OUT.mkdir(parents=True, exist_ok=True)
    name = f"{tag}-{bpm}bpm-j{jitter:g}ms-{time.strftime('%H%M%S')}"
    wav = OUT / f"{name}.wav"
    port = fm1_out_port()
    q = mp.Queue()
    p = mp.Process(target=recorder, args=(wav, seconds + 2.0, q))
    p.start()
    dev_name, api, sr = q.get(timeout=20)
    time.sleep(0.8)                                       # the stream running before the Start
    late = send_clock(port, bpm, jitter, seconds, seed)
    p.join()
    import numpy as np
    late = np.array(late)
    r = analyze(wav, bpm)
    sent = f"sent {len(late)} pulses on {port}, each {late.mean():.3f} ms late on average (sd {late.std():.3f}, max {late.max():.3f})"
    print(f"{name}: recorded {dev_name} ({api}, {sr} Hz)\n  {sent}")
    if not r:
        print("  too few onsets: is T1 playing, the FM-1 on CLOCK USB, its USB audio on?")
        return
    print(f"  {report(r, bpm)}")
    with open(OUT / "results.tsv", "a", encoding="utf-8") as f:
        f.write("\t".join(map(str, [name, bpm, jitter, r["n"], r["missing"], f"{r['bpm_fit']:.3f}", f"{r['res_std']:.3f}",
                                    f"{r['res_pp']:.3f}", f"{r['res_max']:.3f}", f"{r['ioi_std']:.3f}",
                                    f"{late.std():.3f}"])) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("setup")
    r = sub.add_parser("run")
    r.add_argument("--bpm", type=float, default=120.0)
    r.add_argument("--jitter", type=float, default=0.0, help="each pulse late by a random 0..J ms")
    r.add_argument("--seconds", type=float, default=20.0)
    r.add_argument("--tag", default="fm1")
    r.add_argument("--seed", type=int, default=1)
    a = sub.add_parser("analyze")
    a.add_argument("file", type=Path)
    a.add_argument("--bpm", type=float, default=120.0)
    args = ap.parse_args()
    if args.cmd == "setup":
        setup()
    elif args.cmd == "run":
        run(args.bpm, args.jitter, args.seconds, args.tag, args.seed)
    else:
        res = analyze(args.file, args.bpm)
        print(report(res, args.bpm) if res else "too few onsets")


if __name__ == "__main__":
    main()
