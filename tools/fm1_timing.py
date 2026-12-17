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
  fm1_timing.py ramp --profile 120:6,100:2,100:6 [--tag NAME]
                                           a tempo that moves: each BPM:SECONDS goes from the tempo before to BPM in
                                           SECONDS (the first holds), as turning a drum machine's tempo knob. Each
                                           step is compared with the pulse that should have played it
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


def ramp_times(profile):
    """the pulses' times (s from the first) for a profile of (bpm, seconds): each a linear move from the tempo before"""
    segs, t, out = [], 0.0, [0.0]
    prev = profile[0][0]
    for bpm, sec in profile:
        segs.append((t, t + sec, prev, bpm))
        t, prev = t + sec, bpm
    end = t

    def bpm_at(x):
        for a, b, f, g in segs:
            if x < b:
                return f + (g - f) * (x - a) / (b - a) if b > a else g
        return segs[-1][3]
    while out[-1] < end:
        out.append(out[-1] + 60.0 / (bpm_at(out[-1]) * 24.0))
    return out[:-1], segs


def send_pulses(port_name, times):
    import mido
    late = []
    with mido.open_output(port_name) as out:
        start, clock, stop = mido.Message("start"), mido.Message("clock"), mido.Message("stop")
        t0 = time.perf_counter() + 0.3
        while time.perf_counter() < t0:
            pass
        out.send(start)
        for x in times:
            due = t0 + 0.005 + x
            while due - time.perf_counter() > 0.002:
                time.sleep(0.001)
            while time.perf_counter() < due:
                pass
            out.send(clock)
            late.append((time.perf_counter() - due) * 1000.0)
        out.send(stop)
    return late


def analyze_ramp(path, times, segs, skip_steps=8):
    """each onset against its step's pulse (step k: pulse 6k), through the best line from the computer's time to
    the audio's (latency and the two clocks' rates): ms early (-) or late (+), per segment"""
    import numpy as np
    with wave.open(str(path), "rb") as w:
        sr = w.getframerate()
        x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).reshape(-1, w.getnchannels())
    t = onsets(x.mean(axis=1), sr) / sr
    want = np.array(times[::6])                           # each 1/16 step's pulse
    if len(t) < 16:
        return None
    a, b = t[0] - want[0], 1.0
    for _ in range(4):                                    # each onset to its nearest step, the line fitted again
        k = np.clip(np.round(np.interp(t - a, want, np.arange(len(want)))).astype(int), 0, len(want) - 1)
        hold = np.zeros(len(want), bool)                  # the line from the steady parts' last halves only
        for s0, s1, f, g in segs:
            if f == g:
                hold |= (want >= (s0 + s1) / 2) & (want < s1)
        keep = (k >= skip_steps) & hold[k]
        b, a = np.polyfit(want[k[keep]], t[keep], 1)
        pred = a + b * want
        k = np.array([int(np.argmin(np.abs(pred - x))) for x in t])
    keep = k >= skip_steps
    k, t = k[keep], t[keep]
    err = (t - (a + b * want[k])) * 1000.0
    uniq = len(set(k.tolist()))
    rows = []
    for s0, s1, f, g in segs:
        m = (want[k] >= s0) & (want[k] < s1)
        if m.sum() >= 4:
            e = err[m]
            rows.append((f"{f:g}->{g:g}" if f != g else f"{g:g}", s1 - s0, int(m.sum()), float(e.mean()),
                         float(e.min()), float(e.max()), float(e.std())))
    return {"n": len(t), "dupes": len(t) - uniq, "missing": int(k.max() - k.min() + 1 - uniq), "rows": rows,
            "err": err, "want": want[k], "pp": float(err.max() - err.min())}


def ramp(profile, tag):
    OUT.mkdir(parents=True, exist_ok=True)
    prof = [(float(a), float(b)) for a, b in (x.split(":") for x in profile.split(","))]
    times, segs = ramp_times(prof)
    seconds = times[-1]
    name = f"{tag}-ramp-{time.strftime('%H%M%S')}"
    wav = OUT / f"{name}.wav"
    port = fm1_out_port()
    q = mp.Queue()
    p = mp.Process(target=recorder, args=(wav, seconds + 2.0, q))
    p.start()
    dev_name, api, sr = q.get(timeout=20)
    time.sleep(0.8)
    late = send_pulses(port, times)
    p.join()
    import numpy as np
    late = np.array(late)
    r = analyze_ramp(wav, times, segs)
    print(f"{name}: {profile}; recorded {dev_name} ({api}, {sr} Hz); {len(late)} pulses, late {late.mean():.3f} ms avg"
          f" (max {late.max():.3f})")
    if not r:
        print("  too few onsets")
        return
    print(f"  {r['n']} steps ({r['missing']} missing, {r['dupes']} extra); off their pulses: peak-to-peak {r['pp']:.2f} ms")
    print("  segment        s  steps   mean    min    max    std (ms, + late)")
    for lab, sec, n, mean, lo, hi, sd in r["rows"]:
        print(f"  {lab:<12}{sec:4.0f}  {n:5d} {mean:7.2f}{lo:7.2f}{hi:7.2f}{sd:7.2f}")
    np.savetxt(OUT / f"{name}.tsv", np.c_[r["want"], r["err"]], fmt="%.4f", delimiter="\t", header="pulse_s\terr_ms")
    with open(OUT / "results.tsv", "a", encoding="utf-8") as f:
        f.write(f"{name}\tramp {profile}\t{r['n']}\t{r['missing']}\t{r['pp']:.3f}\n")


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
    rp = sub.add_parser("ramp")
    rp.add_argument("--profile", default="120:6,100:3,100:6,130:3,130:6,120:1,120:5")
    rp.add_argument("--tag", default="fm1")
    a = sub.add_parser("analyze")
    a.add_argument("file", type=Path)
    a.add_argument("--bpm", type=float, default=120.0)
    args = ap.parse_args()
    if args.cmd == "setup":
        setup()
    elif args.cmd == "ramp":
        ramp(args.profile, args.tag)
    elif args.cmd == "run":
        run(args.bpm, args.jitter, args.seconds, args.tag, args.seed)
    else:
        res = analyze(args.file, args.bpm)
        print(report(res, args.bpm) if res else "too few onsets")


if __name__ == "__main__":
    main()
