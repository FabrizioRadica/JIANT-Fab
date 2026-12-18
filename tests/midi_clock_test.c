/* SPDX-License-Identifier: GPL-3.0-only
 * External MIDI clock under jitter (src/midi_clock.c): a master at a steady tempo whose pulses arrive late by a
 * random 0..J ms (the USB frame, the TIMER5 poll deferred by a render, a DAW's own timing), through the real queue
 * (midi_enqueue), events_block and the sequencer. Time is simulated in microseconds (MIDI_NOW_US).
 *   - the tempo shown stays the master's (no BPM flicker), and the beat length is not rewritten every quarter beat
 *     (each rewrite rescales every track's step phase);
 *   - the 1/16 steps start on an even grid: the jitter is averaged out (the phase is a line through the pulses), so
 *     their spread around it stays well under the jitter;
 *   - a real tempo change, even of 1 BPM, is followed within three beats (V10.33's tempo: two beats of pulses);
 *   - a clock arriving early or late never makes the transport run away or stall: it runs at most half a pulse past
 *     the next pulse's time;
 *   - a tempo knob turned is followed while it turns, and leaves no offset once it stops. */
#include <stdint.h>
#define MIDI_NOW_US() host_us
static uint32_t host_us;
#define UI_TEST_NO_MAIN 1
#include "ui_test.c"

static uint32_t spike_at, spike_us;   /* pulses spike_at.. held back until spike_us after the first was due */
static uint32_t jit_seed = 12345u;
static uint32_t rnd(uint32_t n) { jit_seed = jit_seed * 1664525u + 1013904223u; return (jit_seed >> 8) % (n ? n : 1u); }

static void clk_setup(void)
{
    ui_power_on();
    memset(&midi_clock, 0, sizeof midi_clock);
    memset(&um, 0, sizeof um); memset(midi_in_source, 0, sizeof midi_in_source);
    mi_r = mi_w = 0; midi_in_overflow = 0; midi_beat_samples = 0;
    fm1_in.notes = kb_prev = 0; fm1_ms = 0; host_us = 0; song.sel = 0;
    song.g[G_CLOCK] = 1;                               /* USB */
    trk[0].p[P_SLEN] = 16; trk[0].p[P_SDIV] = 2;
    for (uint32_t i = 0; i < 16; i++) trk[0].step[i] = (step_t){{(uint8_t)(60 + i)}, 1, ST_NOTE, 0, 100};
    events_block(CTL);
}

/* the run's record */
#define MAXON 512u
static uint32_t on_t[MAXON], n_on;                     /* each step's start (simulated us) */
static uint32_t bpm_min, bpm_max, beat_writes;

/* Plays `beats` beats of a master at `bpm` (x100, e.g. 12000), each pulse late by 0..jit_us, from wall time *t
 * (us) and pulse *p; Start first if start. Records the steps and the tempo after `settle` beats. */
static void run(uint32_t *t, uint32_t bpm100, uint32_t beats, uint32_t jit_us, int start, uint32_t settle)
{
    uint64_t per_ns = 6000000000000ull / ((uint64_t)bpm100 * 24u);    /* ns per pulse (x100 BPM) */
    uint32_t t0 = *t, i, sent = 0, total = beats * 24u, idx = trk[0].seq_idx, beat0 = midi_beat_samples;
    uint32_t due[24 * 64], blk_us = (uint32_t)((uint64_t)CTL * 1000000u / FS);
    for (i = 0; i < total && i < 24u * 64u; i++)
        due[i] = t0 + (uint32_t)((uint64_t)i * per_ns / 1000u) + (jit_us ? rnd(jit_us + 1u) : 0u);
    for (i = 0; spike_us && i < total && i < 24u * 64u; i++)    /* (the poll held up: they arrive together) */
        if (i >= spike_at && (int32_t)(due[spike_at] + spike_us - due[i]) > 0)
            due[i] = due[spike_at] + spike_us;
    if (start) {
        host_us = t0; fm1_ms = t0 / 1000u; midi_enqueue(0xFu | 0xFAu << 8, 1u);
    }
    for (;;) {
        uint32_t now = *t;
        while (sent < total && (int32_t)(due[sent] - now) <= 0) {
            uint32_t s = sent > 0 && (int32_t)(due[sent] - due[sent - 1]) < 0 ? due[sent - 1] : due[sent];
            host_us = s; fm1_ms = s / 1000u;           /* (a USB stream keeps its order) */
            midi_enqueue(0xFu | 0xF8u << 8, 1u);
            sent++;
        }
        host_us = now; fm1_ms = now / 1000u;
        events_block(CTL);
        if (trk[0].seq_idx != idx) {
            idx = trk[0].seq_idx;
            if (n_on < MAXON) on_t[n_on++] = now;
        }
        if (now - t0 >= settle * 24u * (uint32_t)(per_ns / 1000u)) {
            uint32_t b = (uint32_t)song.g[G_BPM];
            bpm_min = b < bpm_min ? b : bpm_min; bpm_max = b > bpm_max ? b : bpm_max;
            if (midi_beat_samples != beat0) { beat_writes++; beat0 = midi_beat_samples; }
        } else
            beat0 = midi_beat_samples;
        *t += blk_us;
        if (sent >= total)
            break;
    }
}
static uint32_t blk_us(void) { return (uint32_t)((uint64_t)CTL * 1000000u / FS); }
static void rec_reset(void) { n_on = 0; bpm_min = 999; bpm_max = 0; beat_writes = 0; }

/* the steps' spread around their best-fitting even grid (us), from step `from` on */
static uint32_t grid_spread(uint32_t from, uint32_t step_us)
{
    int32_t lo = 0x7FFFFFFF, hi = -0x7FFFFFFF;
    for (uint32_t k = from; k < n_on; k++) {
        int32_t d = (int32_t)(on_t[k] - on_t[from]) - (int32_t)((k - from) * step_us);
        lo = d < lo ? d : lo; hi = d > hi ? d : hi;
    }
    return n_on > from ? (uint32_t)(hi - lo) : 0u;
}

static int steady(uint32_t jit_ms)
{
    int bad = 0; uint32_t t = 1000000u; char name[120];
    clk_setup(); rec_reset();
    run(&t, 12000u, 32u, jit_ms * 1000u, 1, 2u);
    snprintf(name, sizeof name, "120 BPM, pulses 0..%u ms late: the BPM shown stays 120 (saw %u..%u)", jit_ms, bpm_min, bpm_max);
    bad += check(name, bpm_min == 120u && bpm_max == 120u);
    snprintf(name, sizeof name, "  the beat length is not rewritten while the master is steady (%u rewrites)", beat_writes);
    bad += check(name, beat_writes <= 1u);
    {
        uint32_t s = grid_spread(16u, 125000u);       /* 1/16 at 120 BPM = 125 ms; after 4 beats */
        snprintf(name, sizeof name, "  1/16 steps on an even grid: spread %u us (0.6 x the jitter, %u ms, + 2 blocks)", s, jit_ms);
        bad += check(name, n_on >= 120u && s <= jit_ms * 600u + 2u * blk_us());
    }
    return bad;
}

/* a part's change (or an engine's load) keeps the audio ISR and so the poll busy: a few pulses arrive together, up to a
 * period late. The steps keep their grid; the phase does not jump to the late stamps */
static int held_poll(void)
{
    int bad = 0; uint32_t t = 1000000u, s; char name[120];
    clk_setup(); rec_reset(); spike_at = 24u * 8u + 5u; spike_us = 16000u;   /* (the pulse before a step: the worst) */
    run(&t, 12000u, 32u, 0u, 1, 2u);
    spike_us = 0;
    s = grid_spread(16u, 125000u);
    snprintf(name, sizeof name, "pulses held 16 ms by a busy poll: 1/16 steps spread %u us (2 blocks + 1 ms)", s);
    bad += check(name, n_on >= 120u && s <= 2u * blk_us() + 1000u);
    return bad;
}

static int follows(void)
{
    int bad = 0; uint32_t t = 1000000u; char name[120];
    clk_setup(); rec_reset();
    run(&t, 12000u, 8u, 3000u, 1, 2u);
    rec_reset(); run(&t, 10000u, 8u, 3000u, 0, 3u);
    snprintf(name, sizeof name, "120 -> 100 BPM (3 ms jitter): shown 100 within three beats (saw %u..%u)", bpm_min, bpm_max);
    bad += check(name, bpm_min == 100u && bpm_max == 100u);
    rec_reset(); run(&t, 10100u, 8u, 3000u, 0, 3u);
    snprintf(name, sizeof name, "100 -> 101 BPM: a 1 BPM change is followed, not held by the deadband (saw %u..%u)", bpm_min, bpm_max);
    bad += check(name, bpm_min == 101u && bpm_max == 101u);
    rec_reset(); run(&t, 17400u, 8u, 1000u, 0, 3u);
    snprintf(name, sizeof name, "101 -> 174 BPM: followed (saw %u..%u)", bpm_min, bpm_max);
    bad += check(name, bpm_min == 174u && bpm_max == 174u);
    return bad;
}

/* the transport against the pulses: after N pulses it is N/6 steps on, whatever the jitter, never ahead */
static int locked(void)
{
    int bad = 0; uint32_t t = 1000000u, steps; char name[120];
    clk_setup(); rec_reset();
    run(&t, 12000u, 16u, 5000u, 1, 2u);
    steps = n_on;
    snprintf(name, sizeof name, "16 beats with 5 ms jitter: %u steps started (64 pulses x6 -> 63 after the first)", steps);
    bad += check(name, steps == 63u || steps == 64u);
    bad += check("  the playhead never runs more than half a pulse past the next one",
                 (int32_t)(midi_clock.rendered - midi_clock.pos) < (int32_t)(midi_clock.pulse_samples * 3u / 2u));
    return bad;
}

/* a tempo knob turned: the master's tempo moves (linearly, from one to the next over `sec` seconds, then held), each
 * 1/16 step against the pulse that should start it (6 a step). While it moves the steps follow within a few ms; once it
 * stops, no offset is left (V10.9.27: the phases rescaled but not the samples rendered past the pulse: after 120 -> 90
 * the steps stayed ~16 ms early; the loop's period two beats behind: ~20 ms off while the knob turned). The bar a part
 * goes in on stays the master's (V10.9.27: chain.bar_pos not rescaled, the bar off by up to half a second) */
#define RP 4096u
static uint32_t rp_t[RP];
static int32_t worst_move, worst_held, worst_bar, worst_steady;  /* (play_profile: steady: any step of a held part) */
static uint32_t k, bars;
static void play_profile(const uint16_t (*prof)[2], uint32_t nprof)   /* {BPM, ms}: moved to linearly, then held */
{
    double a = 0, prev = prof[0][0];
    uint32_t np = 1, i, sent = 0, idx, now, t0 = 1000000u, last_bp = 0;
    worst_move = worst_held = worst_bar = worst_steady = 0; k = bars = 0;
    rp_t[0] = 0;
    for (i = 0; i < nprof; i++) {                                  /* the pulses' times, us from the first */
        double end = a + prof[i][1] * 1000.0, b0 = prev, b1 = prof[i][0];
        while (rp_t[np - 1] < end && np < RP) {
            double x = rp_t[np - 1], bpm = b0 + (b1 - b0) * (x - a) / (end - a);
            rp_t[np] = (uint32_t)(x + 60e6 / (bpm * 24.0) + 0.5); np++;
        }
        a = end; prev = b1;
    }
    clk_setup();
    idx = trk[0].seq_idx; now = t0;
    host_us = t0; fm1_ms = t0 / 1000u; midi_enqueue(0xFu | 0xFAu << 8, 1u);
    while (sent < np) {
        while (sent < np && (int32_t)(t0 + rp_t[sent] - now) <= 0) {
            host_us = t0 + rp_t[sent]; fm1_ms = host_us / 1000u; midi_enqueue(0xFu | 0xF8u << 8, 1u); sent++;
        }
        host_us = now; fm1_ms = now / 1000u;
        events_block(CTL);
        if (last_bp > chain.bar_pos + chain_bar() / 2u) {          /* a bar began (a part goes in): pulse 96 (b + 1) */
            bars++;
            if (96u * bars < np) {
                int32_t e = (int32_t)(now - t0 - rp_t[96u * bars]);
                e = e < 0 ? -e : e; worst_bar = e > worst_bar ? e : worst_bar;
            }
        }
        last_bp = chain.bar_pos;
        if (trk[0].seq_idx != idx) {                               /* step k + 1 started: pulse 6 (k + 1) */
            idx = trk[0].seq_idx; k++;
            if (6u * k < np && k > 8u) {
                int32_t e = (int32_t)(now - t0 - rp_t[6u * k]), ae = e < 0 ? -e : e;
                double at = rp_t[6u * k] / 1000.0, seg = 0; int held = 0;
                for (i = 0; i < nprof; i++) {                     /* held: the second half of a steady part */
                    if (at < seg + prof[i][1]) {
                        held = i == 0 || prof[i][0] == prof[i - 1][0];
                        if (held) worst_steady = ae > worst_steady ? ae : worst_steady;
                        held = held && at > seg + prof[i][1] / 2;
                        break;
                    }
                    seg += prof[i][1];
                }
                if (held) worst_held = ae > worst_held ? ae : worst_held;
                else worst_move = ae > worst_move ? ae : worst_move;
            }
        }
        now += blk_us();
    }
}
static int tempo_knob(void)
{
    static const uint16_t prof[][2] = {{120, 6000}, {100, 3000}, {100, 6000}, {130, 3000}, {130, 6000}, {90, 1000},
                                       {90, 6000}};
    uint32_t blk = blk_us(); int bad = 0; char name[140];
    play_profile(prof, sizeof prof / sizeof prof[0]);
    snprintf(name, sizeof name, "tempo knob 120 -> 100 -> 130 -> 90: steps off their pulses by %d us at most while it "
             "turns (6 ms)", (int)worst_move);
    bad += check(name, k > 200u && worst_move <= 6000);
    snprintf(name, sizeof name, "  and by %d us once it stops: no offset left (2 blocks)", (int)worst_held);
    bad += check(name, worst_held <= (int32_t)(2u * blk));
    snprintf(name, sizeof name, "  the bars (a part, a song's row goes in on one) on the master's: %d us off at most "
             "(6 ms, as the steps)", (int)worst_bar);
    bad += check(name, bars > 12u && worst_bar <= 6000);
    return bad;
}

/* (V10.9.28) the master jumps: 120 -> 80 BPM in 0.3 s. Pulses late in a row with longer intervals are a new tempo, not
 * the poll: the loop takes their period at once (V10.9.27g: the period two beats behind, the steps ~30 ms early for a
 * beat after the jump). And a master's jitter at a fast tempo never passes for one (the tempo shown holds) */
static int tempo_jump(void)
{
    static const uint16_t prof[][2] = {{120, 4000}, {80, 300}, {80, 6000}, {160, 300}, {160, 6000}};
    int bad = 0; char name[140]; uint32_t t = 1000000u;
    play_profile(prof, sizeof prof / sizeof prof[0]);
    snprintf(name, sizeof name, "tempo jump 120 -> 80 -> 160 BPM: steps at the new tempo %d us off at most (6 ms)",
             (int)worst_steady);
    bad += check(name, k > 100u && worst_steady <= 6000);
    clk_setup(); rec_reset(); jit_seed = 785u;
    run(&t, 24000u, 48u, 8000u, 1, 2u);
    snprintf(name, sizeof name, "  240 BPM, pulses 0..8 ms late: not taken for a jump (BPM shown %u..%u)", bpm_min, bpm_max);
    bad += check(name, bpm_min >= 236u && bpm_max <= 241u);
    return bad;
}

int main(void)
{
    int bad = steady(0) + steady(1) + steady(3) + steady(5) + held_poll() + follows() + locked() + tempo_knob() +
              tempo_jump();
    printf("%s\n", bad ? "MIDI CLOCK JITTER TEST FAILED" : "MIDI clock jitter tests passed");
    return bad != 0;
}
