/* SPDX-License-Identifier: GPL-3.0-only
 * Adapted from MIDI clock contributions by ChanceTheMaker and keremimo (2026).
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments
 * Portions Copyright (C) 2026 Juan Ignacio Antonucci (Juan Jiant) */
/* Audio ISR state. Input timestamps keep USB/TRS jitter outside the render loop.
 *
 * (V10.9.28) Times are microseconds (MIDI_NOW_US, usb.c; milliseconds before). The steps no longer follow each pulse's
 * own arrival: a pulse is stamped when the poll sees it, up to a USB frame late, later still when a render defers the
 * poll (several ms under load), and the host's own timing adds its share, so the steps moved by as much (measured on
 * the device's USB audio at 120 BPM from an exact clock: 1/16s from 122.2 to 127.0 ms). A phase-locked loop: where the
 * newest pulse should have arrived (last_us) is the one before it plus the measured period (V10.33's two beats of
 * pulses, mck_sm), moved an eighth of the way to where it did arrive (a late one: at most a quarter period's eighth).
 * The rendering runs at that period and may go up to half a pulse past the next pulse's time (a late pulse is not
 * waited for); a Stop or a lost clock stops it as before. The time it renders to is the audio's own: a block's
 * samples on from the block before, pulled a sixteenth of the way to the clock's time (a half buffer's blocks are
 * rendered back to back, ~3 ms apart in sound but not in the clock: a step fell a block late now and then). The tempo
 * (G_BPM, the steps' length) is V10.33's. */
static struct {
    uint32_t pos, rendered, last_us, start_us, rem, period_us;
    uint32_t pulse_samples, now_us;   /* now_us: the audio's time (midi_clock_advance) */
    uint8_t mode, have_pulse, tempo_valid;
} midi_clock;

/* (V10.33) the tempo of what leads: the pulses' times over up to two beats (48 pulses: a millisecond in a second,
 * USB's frames and Bluetooth's bursts averaged out), smoothed, then a whole BPM held until the measure leaves it by
 * more than 0.6 (V10.32 and before: six pulses, raw: 104 showed 103 105 104.. and the steps' length moved with it).
 * midi_clock.pos steps a 24th of a beat each pulse; between pulses, the loop above (V10.9.28) */
#define MCK_N 48u
static uint32_t mck_t[MCK_N + 1u], mck_n, mck_sm;      /* the pulses' us, how many, a beat's ms (Q8, smoothed) */
static void mck_reset(void) { mck_n = 0; mck_sm = 0; midi_clock.period_us = 0; }   /* (the loop afresh too) */
static __attribute__((noinline)) void midi_clock_transport(uint32_t status, uint32_t us)
{
    mck_reset();
    midi_clock.rem = 0;                            /* (Start, Continue: measured afresh; Stop: no harm) */
    midi_clock.have_pulse = midi_clock.tempo_valid = 0;
    midi_clock.start_us = us;
    if (status == 0xFAu) {                         /* Start: step zero */
        midi_clock.pos = midi_clock.rendered = 0;
        seq_start();
    } else if (status == 0xFBu) {                  /* Continue: preserve the step */
        midi_clock.pos = midi_clock.rendered;
        if (!song.playing)
            motion_begin();
        song.playing = 1;
    } else if (status == 0xFCu) {
        seq_stop();
    }
}

static __attribute__((noinline)) void midi_clock_pulse(uint32_t us)
{
    uint32_t q, span, bpm = 0;
    if (!midi_clock.tempo_valid || (mck_n && us - mck_t[(mck_n - 1u) % (MCK_N + 1u)] > 250000u)) {
        midi_clock.tempo_valid = 1;                /* (the first pulse, or after a gap: measured afresh) */
        mck_reset();
    }
    mck_t[mck_n % (MCK_N + 1u)] = us;
    mck_n++;
    span = mck_n - 1u < MCK_N ? mck_n - 1u : MCK_N;
    if (span >= 6u) {
        uint32_t dt = us - mck_t[(mck_n - 1u - span) % (MCK_N + 1u)];
        if (dt >= span * 2000u && dt <= span * 63000u) { /* (40 .. 240 BPM's pulses, room either side) */
            uint32_t meas = dt * 24u / span * 256u / 1000u, b;   /* (a beat's ms, Q8) */
            mck_sm = !mck_sm ? meas : (uint32_t)((int32_t)mck_sm + ((int32_t)(meas - mck_sm) >> (span < 24u ? 1 : 2)));
            b = 60000u * 256u / mck_sm * 256u + (60000u * 256u % mck_sm) * 256u / mck_sm;   /* BPM, Q8 */
            bpm = (uint32_t)song.g[G_BPM];
            if (!midi_beat_samples || (int32_t)(b - bpm * 256u) > 154 || (int32_t)(bpm * 256u - b) > 154)
                bpm = (b + 128u) >> 8;             /* (held within 0.6 BPM: a whole BPM, steady) */
            bpm = (uint32_t)clamp((int32_t)bpm, 40, 240);
        }
    }
    if (bpm) {
        {
            uint32_t old_beat = beat_samples(), new_beat = (uint32_t)FS * 60u / bpm;
            /* (V10.9.28) the steps' beat against the steps' beat: beat_samples is a multiple of 24 (V10.8.40), the
             * new tempo's must be too, or the two never match and every pulse rescaled every track's phase by
             * 22050 / 22032 at 120 BPM (the steps ran ~0.1 % ahead of the pulses, pulled back by them: uneven 1/16s) */
            if (song.playing && new_beat - new_beat % 24u != old_beat) {
                uint32_t i, ratio = ((new_beat - new_beat % 24u) << 12) / old_beat;
                /* Preserve each track's fractional step phase when the master
                 * changes tempo. The next pulse then lands on its new boundary. */
                for (i = 0; i < NTRK; i++) {
                    if (trk[i].seq_pos < (uint32_t)FS * 2u)
                        trk[i].seq_pos = (uint32_t)(((uint64_t)trk[i].seq_pos * ratio + 2048u) >> 12);
                    if (trk[i].seq_off)
                        trk[i].seq_off = (uint32_t)(((uint64_t)trk[i].seq_off * ratio + 2048u) >> 12);
                }
                if (clk_pos < (uint32_t)FS * 2u)   /* (the metronome's beat as the steps) */
                    clk_pos = (uint32_t)(((uint64_t)clk_pos * ratio + 2048u) >> 12);
            }
            midi_beat_samples = new_beat;
            song.g[G_BPM] = (int16_t)bpm;
        }
    }
    if (song.playing) {
        if (midi_clock.have_pulse) {
            q = beat_samples() + midi_clock.rem;
            midi_clock.pos += q / 24u;
            midi_clock.rem = q % 24u;
        }
        midi_clock.have_pulse = 1;
    }
    midi_clock.pulse_samples = beat_samples() / 24u;
    {   /* the phase-locked loop: the period measured (a beat's ms Q8 / 24, in us), else the tempo's */
        uint32_t per = mck_sm ? mck_sm * 125u / 768u : midi_clock.pulse_samples * 10000u / 441u;   /* (1e6 / FS) */
        int32_t e = (int32_t)(us - (midi_clock.last_us + per));
        /* A pulse late by up to a period is the poll's (a part's change, an engine's load: the audio ISR busy for
         * ms), not the master's: a quarter of a period at most counts. Early by more than a quarter, or later than a
         * period, the master moved (a jump, a new tempo while the period catches up): taken as it is */
        if (midi_clock.period_us && (uint32_t)e + per / 4u < per + per / 4u)
            midi_clock.last_us += per + (e > (int32_t)per / 4 ? (int32_t)per / 4 : e) / 8;
        else
            midi_clock.last_us = us;
        midi_clock.period_us = per;
    }
}

static uint32_t midi_clock_advance(uint32_t now, uint32_t blk)
{
    uint32_t target, elapsed, offset, n = midi_clock.now_us + blk * 1000000u / (uint32_t)FS;
    int32_t d = (int32_t)(now - n);
    now = midi_clock.now_us = (uint32_t)(d + 20000) > 40000u ? now : n + d / 16;   /* (off by 20 ms: afresh) */
    if (!midi_clock.have_pulse || !midi_clock.period_us)
        return 0;
    elapsed = (int32_t)(now - midi_clock.last_us) > 0 ? now - midi_clock.last_us : 0u;
    /* From where the loop puts the newest pulse, at the master's rate: up to half a pulse past the next one's time
     * (a pulse a little late is not waited for), never further. */
    offset = midi_clock.period_us + midi_clock.period_us / 2u;
    if (elapsed > offset)
        elapsed = offset;
    offset = elapsed * midi_clock.pulse_samples / midi_clock.period_us;   /* (< 94 ms x 2757: 32 bits) */
    target = midi_clock.pos + offset;
    n = (int32_t)(target - midi_clock.rendered) > 0 ? target - midi_clock.rendered : 0u;
    if (n > (uint32_t)FS / 8u)
        n = (uint32_t)FS / 8u;
    midi_clock.rendered += n;
    return n;
}

