/* (V10.9.31, engine 13: ADD's number, ADD retired in V10.9.30) MUTANT: JIANT BYTE's MUTANT V6 made small for JIANT
 * FM's room; (V10.9.33, the owner: "tiene que sonar más yoy", "un generador de bajos de dubstep bien extremos",
 * "generalmente es el sonido yoy y variaciones") rebuilt as the yoy the way it is made: a dense source, driven, through
 * two resonant peaks moving against each other as a vocal tract's (F1 a resonant low pass, F2 a band pass: the vowel
 * says i -> o -> i on the wobble), the sample rate dropping with the wobble (the downsampler that makes it "talk"),
 * driven again after, a clean sine sub under it:
 *   SOUND  WAVE (WUB a sine bent by itself, SAW and its twin, GROWL a sine FM'd an octave up, SQUARE; neighbours
 *          mixed, the four in a ring), MORPH (inside the wave: the bend, the detune, the FM index, the width; the
 *          wobble takes it up), DRIVE (before the peaks and after them; past 64 the downsampler and the bitcrush on
 *          the gesture), COMB (V10.9.37, was SUB: a comb tuned to the note, swept by the gesture; the sub fixed)
 *   YOY    PATTERN (STEADY every step says it, E3 E5 OFFBEAT those steps alone), SPEED (the step: 1/2 1/4 1/8 1/8T
 *          1/16 1/32; each step one "yoy"), AMOUNT (how far it moves the vowel, MORPH and the downsampler), VOWEL (the two vowels it moves between: YOY i-o, YAH i-a,
 *          WOW u-a, OI o-i, YEA e-a, WAH u-o, YOU i-u, EOW e-o, AYE a-i, OUI u-i)
 * The wobble's phase from the note, on the song's beats (fx.c deq_beat). The matrix's SHAPE moves MORPH. State in the
 * voice's own: ph[0] the wave, ph[1] its twin, ph[2] the sub; s[0] s[1] F1, s[2] the wobble, s[3] the last beat, s[4]
 * s[5] F2, s[6] the downsampler smoothed, s[7] its held sample (high 16) and clock (low 16). No RAM of its own */
static uint32_t deq_beat;                               /* (fx.c) */
enum { MT_WUB, MT_SAW, MT_GRL, MT_SQR, MT_FM3, MT_DRP, MT_NW };   /* (V10.9.50, BYTE's MUTANT V10: FM 3:1, FM 1:2 after SQUARE) */
/* (V10.9.50, BYTE V10) PATTERN past OFFBEAT: every step a gesture of its own shape: WOW (open -> closed), YOYO (two yoys),
 * STUTTER (four, each cut), RISE (closed -> open) */
enum { MT_PSTEADY, MT_PE3, MT_PE5, MT_POFF, MT_PWOW, MT_PYOYO, MT_PSTUT, MT_PRISE, MT_NPAT };
static const uint16_t MT_PATM[4] = {0x0000u, 0x4949u, 0x1249u, 0x4444u};   /* the 1/16 hits: none, E3 x2, E5, offbeats */
static const uint8_t MT_SPD[6] = {1, 2, 4, 6, 8, 16};  /* half cycles a beat: 1/2 1/4 1/8 1/8T 1/16 1/32 */
/* (V10.9.45, the owner: "la sesión de JIANT BYTE llegó a un resultado bastante satisfactorio": BYTE's MUTANT V9 TALK,
 * YOI-BOI's technique, not its code; here the only mouth, its SIZE and RESO fixed at BYTE's middle, ATTACK on COMB's
 * knob) three formants, band passes in parallel, from a table of vowels (F1 F2 F3 as tsvf cutoffs, their gains x the
 * bands' weights .72 1.28 1.10 / 1.41, /256): EE EH AH OH OO, and the onsets' mouths W and Y */
static const struct { uint16_t c[3]; uint8_t g[3]; } MT_VW[11] = {
    {{11922, 22355, 23930}, {131, 193, 86}},             /* EE  300 2250 3050 Hz */
    {{14567, 21341, 23394}, {131, 186, 88}},             /* EH  500 1850 2750 */
    {{16527, 19633, 23003}, {131, 174, 96}},             /* AH  730 1330 2550 */
    {{14966, 18052, 22689}, {131, 195, 86}},             /* OH  540  980 2400 */
    {{12570, 17315, 22355}, {131, 172, 72}},             /* OO  340  850 2250 */
    {{11922, 15597, 22120}, {131, 163, 60}},             /* W   300  610 2150 */
    {{11377, 22446, 23862}, {131, 186, 90}},             /* Y   270 2290 3010 */
    {{13412, 21534, 23023}, {131, 191, 88}},             /* (V10.9.50, BYTE V10) IH  400 1920 2560 */
    {{15845, 19057, 22668}, {131, 177, 80}},             /* UH  640 1190 2390 */
    {{16005, 20964, 22711}, {131, 186, 92}},             /* AE  660 1720 2410 */
    {{14463, 19710, 20873}, {131, 198, 100}},            /* ER  490 1350 1690 */
};
/* each VOWEL's two vowels, (closed) -> (open): YOY i-o, YAH i-a, WOW u-a, OI o-i, YEA e-a, WAH u-o, YOU i-u, EOW e-o, AYE
 * a-i, OUI u-i */
static const uint8_t MT_VP[14][2] = {{0, 3}, {0, 2}, {4, 2}, {3, 0}, {1, 2}, {4, 3}, {0, 4}, {1, 3}, {2, 0}, {4, 0},
                                     {0, 10}, {4, 9}, {7, 2}, {8, 0}};   /* (V10.9.50, BYTE V10) YER i-er, WAE u-ae, IHA ih-a, UHI uh-i */
/* ATTACK's consonants (T K CH: a noise burst's band and decay) */
static const uint16_t MT_CC[3] = {26693, 21480, 24789}, MT_CK[3] = {2731, 1638, 4551}, MT_CD[3] = {247, 165, 59};
enum { MT_NONE, MT_T, MT_K, MT_CH, MT_W, MT_Y };
#define MT_KQ 561                                        /* (RESO at BYTE's 80: k = 40960 / (28 + 80 x 72 / 127)) */
/* (V10.9.44, the owner: "these sounds have three OTTs, a compressor, a clipper, an EQ: inside the engine, one compact
 * formula that gives that chain's feel") the CHAIN: the voice split in three bands (two one-poles: ~150 Hz, ~2.5 kHz),
 * each band's level followed (its mean, a block's: up fast, down ~25 ms) and brought towards its own target (the
 * EQ: the body's mids the loudest), the gain 2^(p (log2 T - log2 e)), p up to 0.9 (three OTTs stacked: near a full
 * levelling), up to x8 / x1/8; then a clipper. Its state a track's (MUTANT is mono): .eu_keep, set at the note */
/* a track's (MUTANT is mono): the CHAIN's l1 l2 (the splits) e0 e1 e2 (the bands'), TALK's formants' states, the
 * consonant's filter, its envelope (Q15), the note's age (samples, to 70 ms), the noise */
static struct { int32_t ch[5], f[6], c[2]; uint16_t be, age; uint32_t ns; } mt_mx[NTRK] __attribute__((section(".eu_keep.mt")));
static const int32_t MT_CT[3] = {4200, 9000, 6000};   /* (V10.9.59: the highs' 6000, were 9000; V10.9.60: the mids' (the body) 9000, were 7000) */     /* (the bands' targets, their mean |x|: low, mid (the body), high) */
static __attribute__((noinline)) int32_t mt_log2(uint32_t u)   /* log2 u, Q12 (~0.01 octave) */
{
    int32_t n = 31 - __builtin_clz(u | 1u), f = (int32_t)(((u << (31 - n)) >> 19) & 0xFFFu);
    return (n << 12) + f + ((f * (4096 - f)) >> 13) * 11 / 8;   /* (log2 (1 + f) ~ f + .34 f (1 - f)) */
}
static void mutant_note_on(track_t *t, voice_t *v)
{
    if (!v->env) {
        v->ph[0] = v->ph[1] = v->ph[2] = 0; v->s[5] = 0; v->s[0] = 0;
        memset(&mt_mx[(uint32_t)(t - trk) % NTRK], 0, sizeof mt_mx[0]);   /* (the CHAIN, the formants from rest) */
    }
    {                                                    /* TALK: its onset and its consonant from each note */
        __typeof__(&mt_mx[0]) X = &mt_mx[(uint32_t)(t - trk) % NTRK];
        uint32_t k = (uint32_t)clamp(t->p[P_E3], 0, 5);
        X->c[0] = X->c[1] = 0;
        X->age = 0;
        X->be = k - 1u < 3u ? 32767 : 0;                 /* (T K CH) */
        if (!X->ns) X->ns = 0x9E3779B9u;
    }
    v->s[2] = 0;                                         /* (the gesture from the note's start: its beats) */
    v->s[3] = (int32_t)deq_beat;
}
/* (V10.9.59, a user: "mutant suena horrible") the saw's and the square's edges band-limited (a polyBLEP: the two
 * samples round each jump rounded off, so its images above Nyquist no longer fold back as the metallic "birds");
 * mt_dt the note's phase step, Q16 of a cycle (mutant_render) */
static uint32_t mt_dt;
#ifndef MT_HOLD0
#define MT_HOLD0 64                                      /* (V10.9.60: the hold from DRIVE 64, its share up to 5/8 at 127; V10.9.59 96, before 8 at once) */
#endif
#ifndef MT_BODY
#define MT_BODY 200                                      /* (V10.9.60) BODY's level, Q8 */
#endif
static int32_t mt_blep(uint32_t t)                       /* t the phase Q16 past the jump: the residual, Q15 */
{
    uint32_t d = mt_dt;
    int32_t x;
    if (d < 2u) return 0;
    if (t < d) { x = (int32_t)((t << 15) / d); return 2 * x - (x * x >> 15) - 32768; }
    if (t > 65535u - d) { x = (int32_t)(((t - 65536u) << 15) / (int32_t)d); return (x * x >> 15) + 2 * x + 32768; }
    return 0;
}
static __attribute__((noinline)) int32_t mt_osc(uint32_t w, uint32_t ph, uint32_t ph2, uint32_t hp, int32_t mo)
{
    int32_t a, b;
    switch (w) {
    case MT_FM3: return SINE[(ph + (uint32_t)(SINE[(ph * 3u) >> 22] * mo) * 300u) >> 22];   /* (V10.9.50: FM'd at 3:1, a bell's growl) */
    case MT_DRP: return SINE[(ph + (uint32_t)(SINE[hp >> 22] * mo) * 420u) >> 22];   /* (FM'd an octave under: hp the half
                                                         * phase, its subharmonic growl) */
    case MT_WUB: return SINE[(ph + (uint32_t)(SINE[ph >> 22] * mo) * 400u) >> 22];   /* (a sine bent by itself: ~2.4 rad) */
    case MT_GRL: return SINE[(ph + (uint32_t)(SINE[(ph << 1) >> 22] * mo) * 420u) >> 22];   /* (FM'd an octave up) */
    case MT_SQR: {                                       /* (its edges at 0 and at the width, each band-limited) */
        uint32_t t = ph >> 16, pw = 32768u + (uint32_t)mo * 200u;
        pw = pw > 63000u ? 63000u : pw;
        a = t < pw ? 30000 : -30000;
        return a + ((mt_blep(t) - mt_blep((t - pw) & 0xFFFFu)) * 30000 >> 15);
    }
    default:                                             /* SAW: a saw and its twin */
        a = (int32_t)(ph >> 16) - 32768; b = (int32_t)(ph2 >> 16) - 32768;
        if ((ph >> 16) - mt_dt > 65535u - 2u * mt_dt) a -= mt_blep(ph >> 16);   /* (V10.9.62: called near an edge only) */
        if ((ph2 >> 16) - mt_dt > 65535u - 2u * mt_dt) b -= mt_blep(ph2 >> 16);
        return (a + b) >> 1;
    }
}
/* (V10.9.38, the reference's chops) the gate at the note's beat q (Q15): with a PATTERN, its steps sound and the rest
 * a third as loud (V10.9.39), each step cut its last eighth (the gap that makes the chop); STEADY never cut */
static __attribute__((noinline)) int32_t mt_gate(uint32_t q, uint32_t sp, uint32_t pat, int32_t am, uint32_t pi)
{
    uint32_t pos = (q >> 1) * sp, f = pos & 0xFFFFu;
    int32_t fa;
    if (pi == MT_PSTUT) f = (f << 2) & 0xFFFFu, pat = 0xFFFFu;   /* (V10.9.50) STUTTER: four in the step, each a step of
                                                         * its own, cut its last eighth */
    fa = f < 6144u ? (int32_t)(6144u - f) * 3 * am / 127 : 0;   /* (the front, AMOUNT's share: none held) */
    if (!pat) return 32767 + fa;                         /* (STEADY: never cut, its fronts too) */
    if (f > 57344u) return 0;                            /* (the gap) */
    if (fa && ((pat >> ((pos >> 16) & 15u)) & 1u)) return 32767 + fa;   /* (V10.9.40, the
                                                         * owner: "le faltaría más transiente": a step's front up to
                                                         * 1.55x, falling over its first ~9 %) */
    if (!((pat >> ((pos >> 16) & 15u)) & 1u)) return 11000;   /* (V10.9.39: the rest a third, not silent: the
                                                         * reference's chops are its gaps, it is rarely quiet) */
    return f < 1024u ? (int32_t)(f << 5) : 32767;        /* (a 1/64 step's attack: no click) */
}
/* the two neighbour waves mixed (fr: w1's share, /256) */
static __attribute__((noinline)) int32_t mt_mix(uint32_t w0, uint32_t w1, int32_t fr, uint32_t ph, uint32_t ph2, uint32_t hp,
                                                int32_t mo)
{
    int32_t x = mt_osc(w0, ph, ph2, hp, mo);
    return fr ? x + ((mt_osc(w1, ph, ph2, hp, mo) - x) * fr >> 8) : x;
}
/* the gesture at the note's beat q (Q16): its step's "yoy" if PATTERN says that step, times AMOUNT (0 .. 32767) */
static __attribute__((noinline)) int32_t mt_curve(uint32_t q, uint32_t sp, uint32_t pat, int32_t am, uint32_t pi)
{
    uint32_t pos = (q >> 1) * sp, f = pos & 0xFFFFu, c, k = 1u;   /* (the steps, Q16: q x sp / 2; f within the step) */
    if (pat && !((pat >> ((pos >> 16) & 15u)) & 1u)) return 0;
    if (pi == MT_PWOW || pi == MT_PRISE) {               /* (V10.9.50, BYTE V10) WOW open -> closed, RISE closed -> open:
                                                         * half a cosine, in / out over the step's first / last 1/32 */
        c = (uint32_t)(32768 - SINE[((f >> 7) + 256u) & 1023u]) >> 1;
        if (pi == MT_PWOW) { c = 32768u - c; if (f < 2048u) c = c * f >> 11; }
        else if (f > 63488u) c = c * (65536u - f) >> 11;
        return (int32_t)((uint32_t)am * c >> 7);
    }
    if (pi == MT_PYOYO) k = 2u; else if (pi == MT_PSTUT) k = 4u;   /* (YOYO two yoys a step, STUTTER four) */
    return (int32_t)((uint32_t)am * ((uint32_t)(32768 - SINE[(((f * k) >> 6) + 256u) & 1023u]) >> 1) >> 7);
}
/* a band pass on the trapezoidal SVF (dsp.c tsvf_lp's, its band output) */
static inline int32_t mt_bp(const tsvf_t *c, int32_t in, int32_t *st)
{
    int32_t v3 = in - st[1], v1 = (c->a1 * st[0] + c->a2 * v3) >> 13, v2 = st[1] + ((c->a2 * st[0] + c->a3 * v3) >> 13);
    st[0] = 2 * v1 - st[0]; st[1] = 2 * v2 - st[1];     /* (V10.9.62: unclamped, the CPU's; their peak ~37,000 over every
                                                         * preset, vowel and note at full DRIVE, the products' room 262,000) */
    return v1;
}
/* the three formants at the gesture g (Q15): the vowel pair's closed -> open, the onset's mouth (W Y) for its first 70
 * ms; their coefficients and gains (Q8) */
static __attribute__((noinline)) void mt_pose(uint32_t vi, int32_t g, uint32_t at, uint32_t age, tsvf_t *f, int32_t *gn)
{
    uint32_t i, a = MT_VP[vi][0], b = MT_VP[vi][1];
    int32_t w = 0, gw;
    if ((at == MT_W || at == MT_Y) && age < 3087u) {    /* (the onset: smoothstep from W or Y's mouth) */
        int32_t q = (int32_t)(age * 10870u >> 10);      /* (Q15: age / 3087) */
        w = 32768 - ((q * q >> 15) * (98304 - 2 * q) >> 15);
    }
    gw = 32768 - w;
    for (i = 0; i < 3u; i++) {
        int32_t c = MT_VW[a].c[i] + ((MT_VW[b].c[i] - MT_VW[a].c[i]) * g >> 15);
        int32_t gg = MT_VW[a].g[i] + ((MT_VW[b].g[i] - MT_VW[a].g[i]) * g >> 15);
        if (w) {
            uint32_t o = at == MT_W ? 5u : 6u;
            c = (c * gw + MT_VW[o].c[i] * w) >> 15;
            gg = (gg * gw + MT_VW[o].g[i] * w) >> 15;
        }
        tsvf_coef_k(&f[i], c, MT_KQ);
        gn[i] = gg;
    }
}
static void mutant_render(track_t *t, voice_t *v, int32_t *out, uint32_t n, const vmod_t *m)
{
    const int16_t *p = t->p;
    int32_t mo = clamp(p[P_E1] + ((m->shape - (64 << 8)) >> 8), 0, 127), am = clamp(p[P_E6], 0, 127), md, dg;
    int32_t md0, wb, mb, dm, gt, dgt, cgn[3], gn[3], fr, hm;
    uint32_t pat, pi, sp, cq, ea[3], w0, w1, i, b = deq_beat, d, inc = m->inc, inc2, ds;
    int32_t dv = clamp(p[P_E2], 0, 127), drv = 4096 + dv * 240, sub = 60 * 258;
    uint32_t vi = (uint32_t)clamp(p[P_E7], 0, 15), at = (uint32_t)clamp(p[P_E3], 0, 5);
    uint32_t dclk = (uint32_t)v->s[7] & 0xFFFFu;
    int32_t sh = v->s[7] >> 16 << 1;                     /* (the held sample, 16 bits over the clock's: s[7]) */
    tsvf_t fx[3], fc = {0, 0, 0};
    __typeof__(&mt_mx[0]) X = &mt_mx[(uint32_t)(t - trk) % NTRK];
    int32_t *ch = X->ch;
    if (n > CTL) n = CTL;
    /* the gesture: SPEED cuts the note into steps (from the note's start, on the song's beats), each step one "yoy"
     * (the curve 0 -> 1 -> 0, (1 - cos) / 2 of the step), PATTERN which steps say it */
    d = b - (uint32_t)v->s[3];                           /* (the song's beats this block, Q16) */
    v->s[3] = (int32_t)b;
    pi = (uint32_t)clamp(p[P_E4], 0, MT_NPAT - 1);
    pat = pi < 4u ? MT_PATM[pi] : 0u;                    /* (V10.9.50: WOW YOYO STUTTER RISE every step) */
    sp = MT_SPD[clamp(p[P_E5], 0, 5)];                   /* (steps: half of it a beat) */
    md0 = mt_curve((uint32_t)v->s[2], sp, pat, am, pi);
    v->s[2] += (int32_t)d;                               /* (the note's beats, Q16) */
    md = mt_curve((uint32_t)v->s[2], sp, pat, am, pi);
    if (at - 1u < 3u && X->be)                           /* (the consonant's band) */
        tsvf_coef_k(&fc, MT_CC[at - 1u], MT_CK[at - 1u]);
    wb = clamp(p[P_E0], 0, 127) * (MT_NW - 1) * 256 / 127;   /* (the wave where WAVE puts it) */
    fr = wb & 255; w0 = (uint32_t)wb >> 8; w1 = w0 + 1u < MT_NW ? w0 + 1u : w0;   /* (V10.9.50: six in a row, no ring) */
    mb = mo; mo = md0 << 7; dm = ((md - md0) << 7) / (int32_t)(n ? n : 1u);   /* (the gesture, Q22: a ramp) */
    inc2 = inc + (inc >> 12) * (uint32_t)(2 + (mb + ((127 - mb) * md >> 15)) / 8);   /* (the twin: up to ~0.4 %) */
    /* the hold at the references' ~5 kHz on the note's cycle (ds steps a cycle, R / f0: its images stay harmonics) */
    mt_dt = inc >> 16;
    /* (V10.9.59-60) the hold past DRIVE MT_HOLD0 (64; it was from 8, at once), its share 0 -> 5/8 from there to 127 (its
     * images harmonic: the grit), the crush past 110 (CRUSH and its kind there; it was from 64) */
    ds = dv > MT_HOLD0 ? 5080u * 97391u / (inc | 1u) : 0u;
    ds = ds > 1024u ? 1024u : ds < 4u && ds ? 4u : ds;
    cq = dv > 110 ? (uint32_t)((dv - 110) * md >> 15) * 6u / 17u : 0u;   /* (the bitcrush: up to 6 bits off) */
    hm = dv > MT_HOLD0 ? (dv - MT_HOLD0) * 5 * 256 / ((127 - MT_HOLD0) * 8) : 0;   /* (the hold's share, Q8: 5/8 at 127) */
    dg = 4096 + dv * 96;                                 /* (the CHAIN's clipper) */
    {   /* the CHAIN's gains for this block, from its bands' levels (p: DRIVE's, three OTTs at the top) */
        uint32_t j;
        for (j = 0; j < 3u; j++) {
            int32_t o = (dv * 115 >> 7) * (mt_log2((uint32_t)MT_CT[j]) - mt_log2((uint32_t)ch[2 + j] + 16u)) >> 7;
            cgn[j] = (int32_t)(dx_pow2((uint32_t)(16384 + clamp(o, -3 * 4096, j == 2u ? 4096 : 3 * 4096))) >> 8);   /* (Q12;
                                                         * V10.9.59: the highs lifted +6 dB at most, were +18: the fizz) */
            ea[j] = 0;
        }
    }
    gt = mt_gate((uint32_t)v->s[2] - d, sp, pat, am, pi) << 8;
    dgt = ((mt_gate((uint32_t)v->s[2], sp, pat, am, pi) << 8) - gt) / (int32_t)(n ? n : 1u);   /* (the chop's ramp, Q23) */
    for (i = 0; i < n; i++) {
        int32_t mi = mb + ((127 - mb) * (mo >> 7) >> 15), x, y, xi, sm;
        x = mt_mix(w0, w1, fr, v->ph[0], v->ph[1], (v->ph[0] >> 1) | (uint32_t)v->s[5] << 31, mi);   /* (s[5]: the half phase's top bit) */
        mo += dm;
        x = softclip(x * drv >> 12) >> 1;
        /* TALK: the three formants, each its band x k (its peak 1) x its gain, over a little of the source (.4) */
        xi = x >> 2;
        if (vi >= 14u) {                                 /* (V10.9.61, the owner: "más variedad tímbrica") LP: the classic
                                                         * wobble, a resonant low pass the gesture opens (~150 Hz .. 4.5
                                                         * kHz); NOTCH: a band cut sweeping 300 Hz .. 3 kHz (hollow, neuro) */
            int32_t g = (mo >> 7) > 32767 ? 32767 : mo >> 7, bp;
            if (!(i & 15u))
                tsvf_coef_k(&fx[0], vi == 14u ? 8300 + (17700 * g >> 15) : 11900 + (12000 * g >> 15), vi == 14u ? 1300 : 2600);
            bp = mt_bp(&fx[0], xi, &X->f[0]);
            y = vi == 14u ? X->f[1] * 3 : x - ((bp * 2600 >> 12) << 2);
        } else {
            if (!(i & 15u))                              /* (the pose every 16 samples, the gesture's ramp) */
                mt_pose(vi, (mo >> 7) > 32767 ? 32767 : mo >> 7, at, X->age, fx, gn);
            sm = ((mt_bp(&fx[0], xi, &X->f[0]) * MT_KQ >> 12) * gn[0] + (mt_bp(&fx[1], xi, &X->f[2]) * MT_KQ >> 12) * gn[1] +
                  (mt_bp(&fx[2], xi, &X->f[4]) * MT_KQ >> 12) * gn[2]) >> 8;
            y = (x * 102 >> 8) + (sm * 14304 >> 8);
        }
        if (X->be && at - 1u < 3u) {                     /* (ATTACK T K CH: band-limited noise, ~0.5 ms in, decaying) */
            int32_t nz = (int32_t)noise32((int32_t *)&X->ns) >> 18, bb = mt_bp(&fc, nz, X->c) * MT_CK[at - 1u] >> 12;
            int32_t ea0 = X->age < 22u ? (int32_t)X->be * (int32_t)X->age / 22 : X->be;
            y += (bb * ea0 >> 15) * 5;
            X->be = (uint16_t)(X->be - ((X->be * MT_CD[at - 1u]) >> 16) - 1u);
            if (X->be > 32767u) X->be = 0;
        }
        {   /* (V10.9.60, the owner: "siento que me falta cuerpo") BODY: the low mids (a pole at ~500 Hz) driven warm and
             * laid back in under the voice; v->s[0] its state */
            int32_t bd = v->s[0] + ((y - v->s[0]) * 2263 >> 15);
            v->s[0] = bd;
            {   /* (V10.9.62, a user: "mutant really seems to spike the CPU") its saturation a cubic (u - 4/27 u^3 to
                 * u 1.5, as softclip's curve there, without its table): a third of BODY's cost */
                int32_t u = clamp(bd * 5 >> 1, -49152, 49152), a = u >> 3, c = ((a * a) >> 12) * a >> 12;
                y += (u - c - (c * 3 >> 4)) * MT_BODY >> 8;  /* (c Q12 u^3; 32/27 c the Q15 4/27 u^3) */
            }
        }
        if (X->age < 65535u) X->age++;
        if (!ds) sh = y;
        else { uint32_t sg = ((v->ph[0] >> 20) * ds) >> 12;   /* (the cycle's step) */
               if (sg != dclk) dclk = sg, sh = y; }
        y += (sh - y) * hm >> 8;                         /* (the hold, up to 5/8 in: its images ~-8 dB) */
        y = cq ? y >> cq << cq : y;
        y = clamp(y, -200000, 200000) >> 1;
        {   /* the CHAIN: three bands, each to its target, then the clipper */
            int32_t lo, mi2, hi;
            ch[0] += (y - ch[0]) * 700 >> 15; ch[1] += (y - ch[1]) * 11000 >> 15;
            lo = ch[0]; mi2 = ch[1] - ch[0]; hi = y - ch[1];
            if (!(i & 3u)) {                             /* (V10.9.62: the levels a sample in four, the CPU's) */
                ea[0] += (uint32_t)(lo < 0 ? -lo : lo); ea[1] += (uint32_t)(mi2 < 0 ? -mi2 : mi2); ea[2] += (uint32_t)(hi < 0 ? -hi : hi);
            }
            y = (lo * cgn[0] + mi2 * cgn[1] + hi * cgn[2]) >> 12;
            y = softclip(clamp(y, -120000, 120000) * dg >> 12) >> 1;   /* (the clipper) */
        }
        y += SINE[v->ph[2] >> 22] * sub >> 15;
        y = clamp(y, -40000, 40000) * (gt >> 8) >> 15; gt += dgt;   /* (the chop, the sub with it; 32-bit) */
        if (v->ph[0] + inc < v->ph[0]) v->s[5] ^= 1;     /* (V10.9.50: the cycle's wrap, the half phase on) */
        v->ph[0] += inc; v->ph[1] += inc2; v->ph[2] += inc;
        out[i] += voice_amp(y >> 1, m, i) << 1;
    }
    {   /* the bands' levels: their block's mean, up at once, down ~25 ms */
        uint32_t j;
        for (j = 0; j < 3u; j++) {
            int32_t mn = (int32_t)(ea[j] * 4u / (n ? n : 1u)), *e = &ch[2 + j];
            *e += mn > *e ? (mn - *e) >> 1 : (mn - *e) >> 4;
        }
    }
    v->s[7] = (int32_t)(((uint32_t)(clamp(sh, -65536, 65534) >> 1) << 16) | dclk);
}
static const char *const N_MTPAT[MT_NPAT] = {"STEADY", "E3", "E5", "OFFBEAT", "WOW", "YOYO", "STUTTER", "RISE"};
static const char *const N_MTSPD[6] = {"1/2", "1/4", "1/8", "1/8T", "1/16", "1/32"};
static const char *const N_MTAT[6] = {"OFF", "T", "K", "CH", "W", "Y"};
static const char *const N_MTVW[16] = {"YOY", "YAH", "WOW", "OI", "YEA", "WAH", "YOU", "EOW", "AYE", "OUI", "YER", "WAE", "IHA", "UHI",
                                       "LP", "NOTCH"};   /* (V10.9.61: the classic wobble, a filter's, no mouth) */
/* {WAVE, MORPH, DRIVE, SUB, PATTERN, SPEED, AMOUNT, VOWEL}, {A D S R}, fenv, mono */
static const preset_t MUTANT_PRESETS[] = {
    {"YOY", {25, 70, 88, 5, 0, 2, 127, 0}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},   /* (ATTACK Y) */
    {"WUB", {0, 90, 90, 4, 0, 1, 127, 2}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},   /* (W) */
    {"GROWL", {51, 90, 100, 2, 2, 4, 127, 5}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},   /* (K) */
    {"RIDDIM", {76, 40, 90, 1, 3, 3, 127, 1}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},   /* (T) */
    {"METAL", {25, 70, 80, 3, 0, 2, 127, 7}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},   /* (CH) */
    {"CRUSH", {51, 60, 124, 0, 1, 2, 127, 8}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    /* (V10.9.45) BYTE V9's TALK presets (their SIZE and RESO here BYTE's middle) */
    {"TALKER", {25, 70, 40, 5, 0, 2, 127, 0}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    {"YOI", {51, 80, 60, 1, 0, 1, 127, 0}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    {"WAH", {76, 50, 30, 4, 0, 2, 120, 5}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    {"SQUELCH", {25, 90, 80, 2, 3, 4, 127, 4}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    {"OI BOI", {36, 60, 50, 3, 2, 3, 127, 3}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    /* (V10.9.50, BYTE's MUTANT V10) the gestures' shapes, FM 3:1 and 1:2, the four new vowels (WAVE over six: the
     * presets' x 3 / 5, the same waves) */
    {"WOW", {0, 60, 50, 4, MT_PWOW, 2, 127, 5}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},   /* (W) */
    {"YOYO", {25, 70, 70, 0, MT_PYOYO, 1, 127, 0}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    {"STUTTER", {51, 80, 90, 0, MT_PSTUT, 1, 127, 1}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    {"DROP", {127, 80, 80, 0, MT_PSTEADY, 2, 127, 2}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    {"BELL", {102, 60, 60, 2, MT_PSTEADY, 3, 110, 12}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},   /* (K) */
    {"RISE", {25, 90, 80, 5, MT_PRISE, 0, 127, 10}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},   /* (Y) */
    /* (V10.9.61) the filter's wobbles: LP (the classic one, a WUB through a resonant low pass) and NOTCH (a band cut:
     * hollow, neuro) */
    {"LP WOB", {0, 70, 80, 0, MT_PSTEADY, 2, 127, 14}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
    {"NEURO", {40, 90, 100, 2, MT_PSTEADY, 4, 120, 15}, {0, 64, 127, 20}, 0, 1 | TAG(BASS), FX(0, 0, 0, 0), PAT(2)},
};
static const engine_t ENG_MUTANT = {
    .name = "MUTANT",
    .page_title = {"SOUND", "YOY"},
    .edit = {
        {"WAVE", F_PCT, 0, 127, 0, 0},
        {"MORPH", F_PCT, 0, 127, 60, 0},
        {"DRIVE", F_PCT, 0, 127, 70, 0},               /* (V10.9.44: the CHAIN's depth too: three OTTs, the clipper) */
        {"ATTACK", F_ENUM, 0, 5, 0, N_MTAT},          /* (V10.9.45: OFF, T K CH a consonant, W Y an onset's mouth; was COMB) */
        {"PATTERN", F_ENUM, 0, MT_NPAT - 1, 0, N_MTPAT},
        {"SPEED", F_ENUM, 0, 5, 2, N_MTSPD},
        {"AMOUNT", F_PCT, 0, 127, 110, 0},
        {"VOWEL", F_ENUM, 0, 15, 0, N_MTVW},
    },
    .presets = MUTANT_PRESETS,
    .npresets = NELEM(MUTANT_PRESETS),
    .note_on = mutant_note_on,
    .render = mutant_render,
    .knob = {P_E0, P_E2, P_E5, P_E6},
};
