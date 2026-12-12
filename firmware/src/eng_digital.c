/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments */
/* DIGITAL: four-operator FM. */
/* Four sine operators, eight classic 4-operator algorithms (ALG = P_E0, EDIT 1 KNOB 1),
 * op 4 with feedback, one modulation INDEX shaped by a modulator envelope.
 * Phase modulation wraps naturally in the 32-bit phase. */
static const char *const N_FMCHIP[] = {"OFF", "OPN", "OPM"};   /* ChipSloop: EDIT 8, the Genesis's YM2612, the X68000's YM2151 */
static const char *const N_FMALG[] = {"1", "2", "3", "4", "5", "6", "7", "8"};
static const char *const N_RATIO[] = {".5", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "14", "16"};
static const uint16_t RATIO_Q8[15] = {128, 256, 512, 768, 1024, 1280, 1536, 1792, 2048, 2304, 2560, 2816,
                                      3072, 3584, 4096};

static void digital_note_on(track_t *t, voice_t *v)
{
    (void)t;
    v->ph[0] = v->ph[1] = v->ph[2] = 0;
    v->s[7] = 0;                 /* op 4 phase */
    v->s[4] = 1 << 24;           /* modulator envelope, Q24 */
    v->s[5] = v->s[6] = 0;       /* feedback history */
}

/* operator increment = carrier * ratio (Q8) without 32-bit overflow; kept below Nyquist */
static inline uint32_t fm_ratio_inc(uint32_t inc, uint32_t r)
{
    uint32_t lim = 0x73000000u / r;                      /* (inc >> 8) * r must stay < 0x73000000 */
    return (inc >> 8) > lim ? 0x73000000u : (inc >> 8) * r;
}

static inline uint32_t digital_mod(int32_t x, int32_t idx) { return (uint32_t)(x * idx) * 2065u; }

static void digital_render(track_t *t, voice_t *v, int32_t *out, uint32_t n, const vmod_t *m)
{
    const int16_t *p = t->p;
    uint32_t alg = (uint32_t)p[P_E0] & 7u, i;
    uint32_t i1 = m->inc;
    uint32_t i2 = fm_ratio_inc(m->inc, RATIO_Q8[p[P_E1] % 15]), i3 = fm_ratio_inc(m->inc, RATIO_Q8[p[P_E2] % 15]);
    uint32_t i4 = fm_ratio_inc(m->inc, RATIO_Q8[p[P_E3] % 15]);
    int32_t me, idx, fb = p[P_E6], fb1, fb2;                 /* fb1, fb2: op 4 feedback history */
    uint32_t ph0, ph1, ph2, ph4, chip = (uint32_t)p[P_E7];
    /* modulator envelope: decays (MODDEC) towards 25 %, per block */
    v->s[4] += mulq16((1 << 22) - v->s[4], ENV_EXP[p[P_E5] & 127]);
    me = v->s[4] >> 9;                                         /* Q15 */
    idx = (p[P_E4] * me) >> 15;                                 /* 0..127 */
    idx = clamp(idx + ((m->cutoff + m->shape - (64 << 8)) >> 8) + (v->vel - 96) / 4, 0, 127);
    ph0 = v->ph[0];                                             /* state in locals: out[] may alias v->s[] */
    ph1 = v->ph[1];
    ph2 = v->ph[2];
    ph4 = (uint32_t)v->s[7];
    fb1 = v->s[5];
    fb2 = v->s[6];
    for (i = 0; i < n; i++) {
        int32_t o1, o2, o3, o4, s;
        o4 = sine_i((ph4 + digital_mod((fb1 + fb2) >> 1, fb)));
        fb2 = fb1;
        fb1 = o4;
        switch (alg) {
        case 0:
            o3 = sine_i((ph2 + digital_mod(o4, idx)));
            o2 = sine_i((ph1 + digital_mod(o3, idx)));
            s = sine_i((ph0 + digital_mod(o2, idx)));
            break;
        case 1:
            o3 = sine_i(ph2);
            o2 = sine_i((ph1 + digital_mod((o3 + o4) >> 1, idx)));
            s = sine_i((ph0 + digital_mod(o2, idx)));
            break;
        case 2:
            o3 = sine_i(ph2);
            o2 = sine_i((ph1 + digital_mod(o3, idx)));
            s = sine_i((ph0 + digital_mod((o2 + o4) >> 1, idx)));
            break;
        case 3:
            o3 = sine_i((ph2 + digital_mod(o4, idx)));
            o2 = sine_i(ph1);
            s = sine_i((ph0 + digital_mod((o2 + o3) >> 1, idx)));
            break;
        case 4:
            o3 = sine_i((ph2 + digital_mod(o4, idx)));
            o2 = sine_i(ph1);
            o1 = sine_i((ph0 + digital_mod(o2, idx)));
            s = (o1 + o3) >> 1;
            break;
        case 5:
            o3 = sine_i((ph2 + digital_mod(o4, idx)));
            o2 = sine_i((ph1 + digital_mod(o4, idx)));
            o1 = sine_i((ph0 + digital_mod(o4, idx)));
            s = mulq15(o1 + o2 + o3, 10923);           /* / 3 without a divide */
            break;
        case 6:
            o3 = sine_i((ph2 + digital_mod(o4, idx)));
            o2 = sine_i(ph1);
            o1 = sine_i(ph0);
            s = mulq15(o1 + o2 + o3, 10923);           /* / 3 without a divide */
            break;
        default:
            o3 = sine_i(ph2);
            o2 = sine_i(ph1);
            o1 = sine_i(ph0);
            s = (o1 + o2 + o3 + o4) >> 2;
            break;
        }
        ph0 += i1;
        ph1 += i2;
        ph2 += i3;
        ph4 += i4;
        if (chip == 1u)                                /* ChipSloop OPN: the YM2612's 9-bit DAC and its "ladder" */
            s = ((s >> 7) << 7) + (s >= 0 ? 384 : -384);   /* step at the zero crossing (the Genesis's grit) */
        else if (chip) {                               /* OPM: the YM3012's floating DAC, 10 bits of mantissa */
            int32_t a = s < 0 ? -s : s, sh = a >= 16384 ? 6 : a >= 8192 ? 5 : a >= 4096 ? 4 : 3;
            s = (s >> sh) << sh;
        }
        out[i] += mulq15(mulq15(s, amp_at(m, i)), VOICE_FS);   /* full-scale sines: 6 dB below the others */
    }
    v->ph[0] = ph0;
    v->ph[1] = ph1;
    v->ph[2] = ph2;
    v->s[7] = (int32_t)ph4;
    v->s[5] = fb1;
    v->s[6] = fb2;
}

static const preset_t DIGITAL_PRESETS[] = {
    /* ALG R2 R3 R4 INDEX MODDEC FDBK - ; ALG 5 (4 here) = two stacks: 2 -> 1 and 4 -> 3 (the tine) */
    {"RHODES", {4, 1, 1, 14, 26, 35, 0, 0}, {0, 85, 35, 55}, 0, 0, FX(0, 30, 12, 26), XP(P_LD_AMP + 1, 26, P_LRATE + 1, 84)},
    {"DX RHODES", {4, 1, 1, 14, 85, 45, 0, 0}, {0, 82, 40, 55}, 0, 0, FX(0, 45, 20, 30)},
    {"WURLI", {4, 1, 2, 3, 62, 35, 8, 0}, {0, 75, 30, 45}, 0, 0, FX(10, 20, 10, 20), XP(P_LD_AMP + 1, 16, P_LRATE + 1, 89)},
    {"CLAV", {3, 1, 3, 5, 90, 25, 20, 0}, {0, 58, 34, 18}, 0, 0, FX(10, 10, 6, 10)},
    /* house piano: bright, fast hammer, the tine stack for the attack */
    {"M1 PIANO", {4, 1, 2, 13, 74, 30, 12, 0}, {0, 86, 30, 48}, 0, 0, FX(0, 24, 14, 26)},
    /* afro house / amapiano: round keys with a bell on top */
    {"AFRO KEYS", {4, 1, 1, 7, 40, 50, 0, 0}, {0, 82, 40, 60}, 0, 0, FX(0, 30, 26, 36)},
    {"MUSIC BOX", {4, 4, 3, 9, 45, 75, 0, 0}, {0, 90, 0, 75}, 0, 0, FX(0, 10, 32, 45)},
    {"MARIMBA", {4, 4, 1, 1, 60, 30, 0, 0}, {0, 80, 0, 60}, 0, 0, FX(0, 0, 22, 30)},
    {"KALIMBA", {4, 4, 1, 6, 52, 24, 0, 0}, {0, 78, 0, 58}, 0, 0, FX(0, 0, 26, 38)},
    /* pluggnb / cloud rap: a soft bell, lots of space */
    {"PLUGG BELL", {4, 3, 1, 4, 56, 60, 0, 0}, {0, 90, 0, 82}, 0, 0, FX(0, 22, 36, 56)},
    {"GLASS PAD", {4, 2, 1, 5, 34, 100, 0, 0}, {62, 92, 112, 92}, 0, 0, FX(0, 50, 26, 62), XP(P_LD_PIT + 1, 1, P_LRATE + 1, 40)},
    {"FM BASS", {0, 1, 1, 1, 34, 40, 8, 0}, {0, 60, 70, 25}, 0, 1, FX(0, 0, 0, 6), XP(P_GLIDE + 1, 36, P_TRANS + 1, -24)},
    /* SLOOP 2.5: mallets, steel drum, harp, a finger bass */
    {"STEEL DRUM", {4, 2, 2, 2, 45, 45, 0, 0}, {0, 88, 0, 66}, 0, 0, FX(0, 12, 18, 30)},
    {"GLOCKEN", {4, 5, 1, 8, 40, 60, 0, 0}, {0, 95, 0, 85}, 0, 0, FX(0, 0, 24, 40), XP(P_TRANS + 1, 12)},
    {"CELESTA", {4, 2, 1, 4, 30, 50, 0, 0}, {0, 84, 0, 70}, 0, 0, FX(0, 15, 20, 40), XP(P_TRANS + 1, 12)},
    {"XYLOPHONE", {4, 4, 3, 3, 70, 18, 0, 0}, {0, 77, 0, 58}, 0, 0, FX(0, 0, 14, 26), XP(P_TRANS + 1, 12)},
    {"HARP", {4, 1, 1, 2, 45, 30, 10, 0}, {0, 92, 0, 80}, 0, 0, FX(0, 15, 20, 50)},
    {"BASS GTR", {4, 1, 1, 2, 40, 30, 6, 0}, {0, 76, 40, 22}, 0, 1, FX(0, 0, 0, 6), XP(P_TRANS + 1, -24)},
    {"TUBE BELL", {4, 6, 1, 13, 50, 90, 0, 0}, {0, 100, 0, 90}, 0, 0, FX(0, 10, 25, 50)},
    {"FM PLUCK", {4, 2, 1, 3, 70, 15, 0, 0}, {0, 78, 0, 54}, 0, 0, FX(0, 10, 28, 30)},
    {"FM GRAND", {4, 1, 2, 12, 60, 40, 10, 0}, {0, 90, 20, 60}, 0, 0, FX(0, 20, 14, 30)},
    /* ChipSloop: the Genesis (CHIP = OPN: the YM2612's DAC grit). FDBK kept at 10..12: past ~16 op 4's feedback
     * turns to noise (v1.3: SLAP, BASS, LEAD were 40..90 and hissed) */
    {"GEN SLAP", {0, 1, 3, 1, 70, 28, 10, 1}, {0, 64, 60, 20}, 0, 1, FX(0, 0, 0, 6), XP(P_TRANS + 1, -12)},
    {"GEN BASS", {0, 1, 1, 1, 60, 50, 12, 1}, {0, 60, 80, 20}, 0, 1, FX(0, 0, 0, 4), XP(P_TRANS + 1, -24)},
    {"GEN BRASS", {4, 1, 1, 2, 70, 70, 12, 1}, {14, 80, 100, 30}, 0, 0, FX(0, 10, 14, 20)},
    {"GEN LEAD", {6, 1, 2, 1, 50, 60, 12, 1}, {0, 70, 110, 30}, 0, 0, FX(0, 0, 26, 18), XP(P_LD_PIT + 1, 1, P_LRATE + 1, 90)},
    {"GEN EPIANO", {4, 1, 1, 14, 80, 45, 0, 1}, {0, 82, 40, 55}, 0, 0, FX(0, 30, 18, 26)},
    {"GEN BELL", {4, 1, 1, 7, 60, 80, 0, 1}, {0, 95, 0, 80}, 0, 0, FX(0, 0, 26, 36)},
    {"GEN ORGAN", {7, 2, 3, 4, 0, 60, 12, 1}, {0, 60, 120, 20}, 0, 0, FX(0, 20, 10, 20)},
    /* ChipSloop: the X68000 (CHIP = OPM: the YM2151 through the YM3012's floating DAC) */
    {"OPM BRASS", {3, 1, 1, 1, 70, 60, 12, 2}, {10, 80, 100, 30}, 0, 0, FX(0, 15, 12, 22)},
    {"OPM BASS", {0, 1, 2, 1, 64, 40, 10, 2}, {0, 60, 70, 20}, 0, 1, FX(0, 0, 0, 4), XP(P_TRANS + 1, -24)},
    {"OPM LEAD", {6, 2, 1, 3, 55, 70, 12, 2}, {2, 70, 110, 30}, 0, 0, FX(0, 10, 28, 22),
     XP(P_GLIDE + 1, 30, P_LD_PIT + 1, 1, P_LRATE + 1, 88)},
    {"OPM STRING", {5, 1, 2, 1, 30, 100, 8, 2}, {50, 90, 115, 80}, 0, 0, FX(0, 60, 20, 55)},
    {"OPM EPIANO", {4, 13, 1, 1, 40, 40, 0, 2}, {0, 84, 40, 55}, 0, 0, FX(0, 30, 16, 28)},
    /* ChipSloop: shmup (the late arcade's clean 16-bit sample boards) */
    {"SHMUP BELL", {4, 5, 1, 6, 64, 70, 0, 0}, {0, 92, 0, 70}, 0, 0, FX(0, 10, 32, 40)},
    {"SHMUP HIT", {0, 13, 9, 1, 100, 40, 12, 0}, {0, 78, 0, 50}, 0, 0, FX(20, 0, 20, 40)},
    {"SHMUP TRPT", {3, 1, 1, 1, 80, 50, 10, 0}, {6, 80, 110, 30}, 0, 0, FX(0, 10, 20, 40), XP(P_LD_PIT + 1, 1, P_LRATE + 1, 88)},
    /* ChipSloop: the PC-98 (its YM2203 / YM2608 through a floating DAC, as OPM) */
    {"PC98 BRASS", {3, 1, 1, 1, 75, 55, 12, 2}, {12, 80, 105, 30}, 0, 0, FX(0, 10, 16, 24)},
    {"PC98 LEAD", {2, 1, 1, 1, 60, 70, 14, 2}, {2, 70, 110, 30}, 0, 0, FX(0, 10, 28, 24), XP(P_LD_PIT + 1, 1, P_LRATE + 1, 88)},
    {"PC98 BASS", {1, 1, 1, 1, 60, 50, 12, 2}, {0, 60, 90, 20}, 0, 1, FX(0, 0, 0, 4), XP(P_TRANS + 1, -24)},
    {"PC98 SYNTH", {4, 2, 1, 2, 70, 30, 8, 2}, {0, 70, 40, 40}, 0, 0, FX(0, 20, 26, 30)},
    /* ChipSloop: Konami's X68000 sports sound (Namachuukei 68): OPM slap, stadium organ, cheer trumpet */
    {"OPM SLAP", {0, 1, 3, 1, 70, 28, 10, 2}, {0, 64, 60, 20}, 0, 1, FX(0, 0, 0, 6), XP(P_TRANS + 1, -12)},
    {"OPM ORGAN", {7, 2, 3, 4, 0, 60, 12, 2}, {0, 60, 120, 20}, 0, 0, FX(0, 30, 10, 30)},
    {"OPM TRUMPT", {3, 1, 1, 1, 85, 40, 10, 2}, {4, 80, 110, 25}, 0, 0, FX(0, 0, 14, 22), XP(P_LD_PIT + 1, 1, P_LRATE + 1, 90)},
    {"OPM GUITAR", {0, 1, 1, 2, 90, 50, 16, 2}, {0, 80, 100, 35}, 0, 0, FX(40, 10, 20, 24)},
    {"OPM BELLS", {4, 4, 1, 7, 50, 70, 0, 2}, {0, 95, 0, 75}, 0, 0, FX(0, 10, 26, 36)},
};

/* (after Clipper 1.2) UNISON (voice.c unison_spread): the four operators moved together by r (Q32) of a turn of
 * the note, each by its ratio's share (phases 0 at each note: every voice in phase) */
static void digital_spread(track_t *t, voice_t *v, uint32_t r)
{
    const int16_t *p = t->p;
    v->ph[0] += r;
    v->ph[1] += (uint32_t)(((uint64_t)r * RATIO_Q8[p[P_E1] % 15]) >> 8);
    v->ph[2] += (uint32_t)(((uint64_t)r * RATIO_Q8[p[P_E2] % 15]) >> 8);
    v->s[7] = (int32_t)((uint32_t)v->s[7] + (uint32_t)(((uint64_t)r * RATIO_Q8[p[P_E3] % 15]) >> 8));
}

static const engine_t ENG_DIGITAL = {
    "DIGITAL", {"OPS", "MOD"},
    {
        {"ALG", F_ENUM, 0, 7, 0, N_FMALG, 0},
        {"R2", F_ENUM, 0, 14, 1, N_RATIO, 0},
        {"R3", F_ENUM, 0, 14, 1, N_RATIO, 0},
        {"R4", F_ENUM, 0, 14, 1, N_RATIO, 0},
        {"IDX", F_PCT, 0, 127, 60, 0, 0},
        {"MDEC", F_TIME, 0, 127, 60, 0, 0},
        {"FB", F_PCT, 0, 127, 0, 0, 0},
        {"CHIP", F_ENUM, 0, 2, 0, N_FMCHIP, 0},
    },
    DIGITAL_PRESETS, sizeof(DIGITAL_PRESETS) / sizeof(DIGITAL_PRESETS[0]), -1, digital_note_on, digital_render,
    0xFD20, {P_E4, P_E5, P_E6, P_REL},
};
