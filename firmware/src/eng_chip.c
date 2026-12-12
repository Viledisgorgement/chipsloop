/* SPDX-License-Identifier: GPL-3.0-only
 * ChipSloop: the CHIP engine, a chiptune voice in the manner of the 8-bit sound chips.
 *
 * WAVE   P12 / P25 / P50 / P75: a pulse of 12.5 / 25 / 50 / 75 %; TRI: the 32-step, 4-bit staircase
 *        triangle; WAVE: a 32-sample, 4-bit wave table (LOFI's sixteen, eng_lofi.c WRAM); NOIS: a 15-bit
 *        noise register, long loop; METL: its short (93-step) loop, the "metallic" tone
 * DUTY   (pulses) a duty macro, stepped on the 60 Hz frame clock: FIX keeps WAVE's duty; plucks, swells,
 *        PWM loops and trills; (WAVE) the table; (TRI, noise) unused
 * ENV    ADSR: the track's ADSR as on the other engines; CONST: full volume while held; D0..D15: a 4-bit
 *        stepped decay (divider 0..15 on the 240 Hz envelope clock); L1..L15: the same, looping
 * SWP    a pitch sweep from the note's start, -63 (down) .. 63 (up), 1/64 semitone a frame per step
 * ARP    a hardware arpeggio: the chord's notes in turn, one every SPD frames (OCT, MAJ, MIN, 5TH, 7THs,
 *        SUS4, DIM, two octaves, up-and-down, trills)
 * SPD    frames per arpeggio step (1 = 60 Hz, the classic "chord on one channel")
 * VIB    a delayed vibrato (it starts 12 frames after the note), stepped as a tracker's, up to a semitone
 * TONE   a one-pole low-pass on the output (127 = open, the raw chip)
 * PSG    (WAVE PSG / PSGN / PSGP) the Sega SN76489: a square on a 10-bit divider of 3.58 MHz / 32 (high notes
 *        off-key, nothing below ~109 Hz), its volume in 2 dB steps; PSGN: the 16-bit white noise; PSGP: the
 *        periodic noise at the key's pitch (the Genesis's buzzy PSG bass)
 * SSG    (WAVE SSG / SBUZ / TBUZ) the PC-98's YM2203 SSG (an AY-3-8910): a square on its 12-bit divider, its
 *        volume in 3 dB steps; SBUZ / TBUZ: its envelope run at the key's pitch, saw or triangle, 32 log steps
 *        (the buzzy SSG bass)
 *
 * The voice state: ph[0] the oscillator, ph[1] the noise clock, s[0] the noise register, s[1] the frame
 * clock (Q16), s[2] frames since the note-on, s[3] the sweep (1/64 semitone), s[4] the low-pass, s[5] the
 * stepped envelope (volume bits 0..3, divider bits 4..7), s[6] its 240 Hz clock (Q16), s[7] the held sample. */
static const char *const N_CWAVE[] = {"P12", "P25", "P50", "P75", "TRI", "WAVE", "NOIS", "METL", "PSG", "PSGN", "PSGP",
                                     "SSG", "SBUZ", "TBUZ"};
enum { CW_P12, CW_P25, CW_P50, CW_P75, CW_TRI, CW_WAVE, CW_NOIS, CW_METL, CW_PSG, CW_PSGN, CW_PSGP, CW_SSG, CW_SBUZ,
       CW_TBUZ };
/* the SN76489's 16 levels, 2 dB apart (Q15; 15 = off) */
static const uint16_t PSG_VOL[16] = {32767, 26028, 20675, 16422, 13045, 10362, 8231, 6538, 5193, 4125, 3277, 2603,
                                     2067, 1642, 1304, 0};
/* the SSG's: 3 dB apart */
static const uint16_t SSG_VOL[16] = {32767, 23197, 16422, 11626, 8231, 5827, 4125, 2920, 2067, 1464, 1036, 734, 519,
                                     368, 260, 0};
/* its envelope: 32 steps 1.5 dB apart, low to high, the mean taken off */
static const int16_t SSG_ENV[32] = {-6275, -6246, -6211, -6170, -6121, -6063, -5993, -5911, -5813, -5697, -5559, -5394,
                                    -5199, -4967, -4691, -4363, -3973, -3510, -2960, -2305, -1528, -604, 495, 1800,
                                    3352, 5196, 7387, 9992, 13088, 16767, 21140, 26337};
static const char *const N_CDUTY[] = {"FIX", "PLUK", "PLK2", "SWEL", "BLIP", "PWM", "PWMS", "ALT",
                                      "ALT2", "TRIL", "WAH", "THIN", "FAT", "BUZZ", "STEP", "RAND", 0};
static const char *const N_CENV[] = {"ADSR", "CONST", "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "D8", "D9",
                                     "D10", "D11", "D12", "D13", "D14", "D15", "L1", "L2", "L3", "L4", "L5", "L6",
                                     "L7", "L8", "L9", "L10", "L11", "L12", "L13", "L14", "L15"};
static const char *const N_CARP[] = {"OFF", "OCT", "MAJ", "MIN", "5TH", "MAJ7", "MIN7", "SUS4", "DIM", "OCT2",
                                     "MAJ+", "MIN+", "UPDN", "TRL1", "TRL2", "POW"};
static const char *const N_CNONE[] = {"--", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

/* the duty macros: duties in eighths (1..7), one a frame; len: the steps; loop: from which step it loops
 * (len = held on the last). FIX (0) is not here: it keeps WAVE's duty */
static const struct { uint8_t len, loop, d[12]; } CDUTY[16] = {
    {0, 0, {0}},
    {3, 3, {4, 2, 1}},                                   /* PLUK: 50 > 25 > 12.5, the NES lead attack */
    {4, 4, {6, 4, 2, 2}},                                /* PLK2: 75 > 50 > 25 */
    {4, 4, {1, 2, 3, 4}},                                /* SWEL: thin to round */
    {2, 2, {2, 4}},                                      /* BLIP: one frame thin, then square */
    {12, 0, {1, 2, 3, 4, 5, 6, 7, 6, 5, 4, 3, 2}},       /* PWM: a fast pulse-width loop */
    {12, 0, {2, 2, 3, 3, 4, 4, 5, 5, 4, 4, 3, 3}},       /* PWMS: a slow, narrower one */
    {2, 0, {2, 4}},                                      /* ALT: 25 / 50 a frame each */
    {2, 0, {1, 4}},                                      /* ALT2: 12.5 / 50 */
    {4, 0, {1, 1, 2, 2}},                                /* TRIL: a chorus-like wobble */
    {6, 6, {4, 4, 2, 2, 1, 1}},                          /* WAH: rounder to thinner */
    {1, 1, {1}},                                         /* THIN: 12.5 % whatever WAVE says */
    {1, 1, {4}},                                         /* FAT: 50 % whatever WAVE says */
    {3, 0, {1, 7, 4}},                                   /* BUZZ */
    {8, 8, {7, 6, 5, 4, 3, 2, 1, 1}},                    /* STEP: 87.5 down to 12.5 */
    {7, 0, {3, 1, 4, 2, 6, 1, 5}},                       /* RAND: a fixed scramble */
};
/* the arpeggios: semitones above the note, n of them */
static const struct { uint8_t n; int8_t st[6]; } CARP[16] = {
    {1, {0}}, {2, {0, 12}}, {3, {0, 4, 7}}, {3, {0, 3, 7}}, {2, {0, 7}}, {4, {0, 4, 7, 11}}, {4, {0, 3, 7, 10}},
    {3, {0, 5, 7}}, {3, {0, 3, 6}}, {3, {0, 12, 24}}, {4, {0, 4, 7, 12}}, {4, {0, 3, 7, 12}},
    {6, {0, 4, 7, 12, 7, 4}}, {2, {0, 1}}, {2, {0, 2}}, {3, {0, 7, 12}},
};

static const param_desc_t CHIP_WAVNUM = {"WAV#", F_INT, 0, 15, 0, N_WRAM, 0};   /* = edit[1] but the names */
static const param_desc_t CHIP_NODUTY = {"----", F_INT, 0, 15, 0, N_CNONE, 0};

static const param_desc_t *chip_desc(const track_t *t, uint32_t k)
{
    if (k == 1u && t->p[P_E0] == CW_WAVE)
        return &CHIP_WAVNUM;
    if (k == 1u && (t->p[P_E0] == CW_TRI || t->p[P_E0] >= CW_NOIS))   /* (and the PSG: always square) */
        return &CHIP_NODUTY;
    return 0;
}

#define CFRAME_Q16 ((60u * CTL * 65536u) / FS)        /* 60 Hz frames per control tick, Q16 */
static int32_t chip_lb(const track_t *t) { return t->p[P_E2] - 1; }   /* LOFI's envelope number, -1 = ADSR */

static void chip_note_on(track_t *t, voice_t *v)
{
    int32_t lb = chip_lb(t);
    v->s[0] = 0x7FFF;
    v->s[1] = 0;
    v->s[2] = 0;
    v->s[3] = 0;
    v->s[4] = 0;
    v->s[5] = 15 | (lb > 0 ? (step_period(lb) & 15) << 4 : 0);
    v->s[6] = 0;
    v->s[7] = 0;
}

/* as lofi_amp (eng_lofi.c) on its own state: the stepped envelope is the amplitude, the ADSR gates it */
static int32_t chip_amp(track_t *t, voice_t *v, int32_t adsr)
{
    int32_t b = chip_lb(t), vol = v->s[5] & 15, div = (v->s[5] >> 4) & 15;
    if (b < 0)
        return adsr;
    if (!v->active)
        return 0;
    if (v->stage == 3u) {
        if (v->env < (1 << 24) / 100 || (b >= 1 && b <= 16 && !vol)) {
            v->env = 0;
            v->stage = 0;
            v->active = 0;
            return 0;
        }
    } else {
        v->env = 1 << 24;
    }
    if (!b)
        return 15 * Q4;
    v->s[6] += (int32_t)FRAME_Q16;
    while (v->s[6] >= 65536) {
        v->s[6] -= 65536;
        if (div) {
            div--;
        } else {
            div = step_period(b);
            if (vol)
                vol--;
            else if (b > 16)
                vol = 15;
        }
    }
    v->s[5] = vol | div << 4;
    return vol * Q4;
}

static void chip_render(track_t *t, voice_t *v, int32_t *out, uint32_t n, const vmod_t *m)
{
    const int16_t *p = t->p;
    uint32_t wave = (uint32_t)p[P_E0] > CW_TBUZ ? CW_P50 : (uint32_t)p[P_E0], dm = (uint32_t)p[P_E1] & 15u, i, frame = (uint32_t)v->s[2];
    uint32_t ph0 = v->ph[0], ph1 = v->ph[1], lfsr = (uint32_t)v->s[0], inc, ninc, duty, d8;
    vmod_t m0;
    int32_t pitch, lp = v->s[4], held = v->s[7], lpk = 3000 + (p[P_E7] << 8) + (m->cutoff > 0 ? m->cutoff : 0);
    const uint8_t *wr = WRAM[dm];
    uint32_t ar = (uint32_t)p[P_E4] & 15u, spd = (uint32_t)clamp(p[P_E5], 1, 8);
    /* the 60 Hz frame clock: the sweep, the macros and the vibrato step once a frame */
    v->s[1] += (int32_t)CFRAME_Q16;
    while (v->s[1] >= 65536) {
        v->s[1] -= 65536;
        frame++;
        if (v->s[3] > -6144 && v->s[3] < 6144)        /* up to 8 octaves either way */
            v->s[3] += p[P_E3];
    }
    v->s[2] = (int32_t)(frame > 0xFFFFu ? 0xFFFFu : frame);
    /* the duty: WAVE's, or the macro's step for this frame */
    d8 = wave <= CW_P75 ? (wave == CW_P12 ? 1u : wave == CW_P25 ? 2u : wave == CW_P50 ? 4u : 6u) : 4u;
    if (dm && wave <= CW_P75) {
        uint32_t len = CDUTY[dm].len, lo = CDUTY[dm].loop, k = frame;
        if (k >= len)
            k = lo < len ? lo + (k - lo) % (len - lo) : len - 1u;
        d8 = CDUTY[dm].d[k];
    }
    duty = d8 << 29;
    /* the pitch: the note, the sweep, the arpeggio's step, the vibrato */
    pitch = m->pitch16 + v->s[3] / 4 + CARP[ar].st[(frame / spd) % CARP[ar].n] * 16;
    if (p[P_E6] && frame >= 12u) {                    /* a stepped triangle, 16 frames a cycle (3.75 Hz x 2) */
        uint32_t k = (frame - 12u) & 15u;
        int32_t tri = (int32_t)(k < 8u ? k : 16u - k) - 4;   /* -4..4 */
        pitch += tri * p[P_E6] * 4 / 127;             /* up to a semitone (16) each way */
    }
    inc = pitch_inc((uint32_t)clamp(pitch, 0, 2047));
    if (m->fine)                                      /* UNISON's detune and TUNE (as m->inc has them) */
        inc += (uint32_t)(((int32_t)(inc >> 12)) * m->fine);
    ninc = pitch + 48 * 16 >= 2047 ? 0xFFFFFFFFu   /* the noise clocked 4 octaves up; past the top, every sample */
                                   : pitch_inc((uint32_t)clamp(pitch + 48 * 16, 0, 2047));
    if (lpk > 32767)
        lpk = 32767;
    if (wave >= CW_PSG && wave <= CW_SSG) {           /* the SN76489 / the SSG: the pitch on the chip's divider */
        const uint32_t K16 = wave == CW_SSG ? (uint32_t)(62400.0 / FS * 268435456.0)    /* the clock / FS, Q28 */
                                            : (uint32_t)(3579545.0 / 32.0 / FS * 268435456.0);
        const uint16_t *vt = wave == CW_SSG ? SSG_VOL : PSG_VOL;
        uint32_t top = wave == CW_SSG ? 4095u : 1023u;
        uint32_t tg = wave != CW_PSGP ? inc : inc > 0x0FFFFFFFu ? 0xFFFFFFF0u : inc << 4;   /* periodic: 16 shifts */
        uint32_t nd = (K16 + (tg >> 5)) / ((tg >> 4) | 1u), a, k;              /* (32-bit divides) a period */
        nd = nd < 1u ? 1u : nd > top ? top : nd;
        tg = (K16 / nd) << 4;
        if (wave == CW_PSGP)
            ninc = tg;
        else {
            inc = tg;
            ninc = tg << 1;
        }
        a = (uint32_t)clamp(m->amp1, 0, 32767);       /* the volume in 2 dB steps, once a block */
        for (k = 0; k < 15u && vt[k] > a + (a >> 3); k++)
            ;
        m0 = *m;
        m0.amp0 = m0.amp1 = vt[k];
        m = &m0;
    }
    for (i = 0; i < n; i++) {
        int32_t s;
        switch (wave) {
        case CW_TRI: {                                /* 32 steps, 4 bits: 15..0, 0..15 */
            uint32_t k = ph0 >> 27;
            s = (int32_t)(k < 16u ? 15u - k : k - 16u) * (2 * Q4) - 15 * Q4;
            break;
        }
        case CW_WAVE: {
            uint32_t k = ph0 >> 27, b = wr[k >> 1];
            b = (k & 1u) ? b & 15u : b >> 4;
            s = ((int32_t)b * 2 - 15) * Q4;
            break;
        }
        case CW_PSGN:
        case CW_PSGP: {                               /* the Sega PSG's 16-bit register: white taps 0 and 3 */
            uint32_t o = ph1;
            ph1 += ninc;
            if (ph1 < o) {
                uint32_t fb = wave == CW_PSGN ? (lfsr ^ (lfsr >> 3)) & 1u : lfsr & 1u;
                lfsr = (lfsr >> 1) | fb << 15;
            }
            if (wave == CW_PSGP)                          /* one bit in 16 low: the pulse, its mean taken off */
                s = (lfsr & 1u) ? -Q4 : 15 * Q4;
            else
                s = (lfsr & 1u) ? 15 * Q4 : -15 * Q4;
            break;
        }
        case CW_PSG:
        case CW_SSG:
            s = (int32_t)ph0 < 0 ? -15 * Q4 : 15 * Q4;
            break;
        case CW_SBUZ:                                 /* the envelope's shape 8 (falling) and 10 (down, up) */
            s = SSG_ENV[31u - (ph0 >> 27)];
            break;
        case CW_TBUZ: {
            uint32_t k = ph0 >> 26;
            s = SSG_ENV[k < 32u ? 31u - k : k - 32u];
            break;
        }
        case CW_NOIS:
        case CW_METL: {
            uint32_t o = ph1;
            ph1 += ninc;
            if (ph1 < o) {                            /* one clock of the register */
                uint32_t tap = wave == CW_METL ? 6u : 1u;
                lfsr = (lfsr >> 1) | (((lfsr ^ (lfsr >> tap)) & 1u) << 14);
            }
            s = (lfsr & 1u) ? 15 * Q4 : -15 * Q4;
            break;
        }
        default:                                      /* minus its mean: no DC for the narrow pulses */
            s = (ph0 < duty ? 15 * Q4 : -15 * Q4) - 15 * Q4 * ((int32_t)d8 * 2 - 8) / 8;
            break;
        }
        held = s;
        ph0 += inc;
        lp += mulq15(clamp(held - lp, -65535, 65535), lpk);
        out[i] += mulq15(mulq15(lp, amp_at(m, i)), VOICE_FS);
    }
    v->ph[0] = ph0;
    v->ph[1] = ph1;
    v->s[0] = (int32_t)lfsr;
    v->s[4] = lp;
    v->s[7] = held;
}

/* UNISON (voice.c unison_spread): the oscillator from its own place, the noise register too */
static void chip_spread(track_t *t, voice_t *v, uint32_t r)
{
    uint32_t k = r >> 28, x = (uint32_t)v->s[0] & 0xFFFFu;
    v->ph[0] += r;
    if (t->p[P_E0] == CW_PSGP)                        /* the periodic pattern turned, not scrambled */
        v->s[0] = (int32_t)(((x >> k) | (x << (16u - k))) & 0xFFFFu);
    else
        v->s[0] = (int32_t)(((uint32_t)v->s[0] ^ (r >> 17)) & 0x7FFFu);
    if (!v->s[0])
        v->s[0] = 1;
}

/* {WAVE, DUTY, ENV, SWP, ARP, SPD, VIB, TONE} */
static const preset_t CHIP_PRESETS[] = {
    {"NES LEAD", {CW_P50, 1, 0, 0, 0, 1, 50, 127}, {0, 60, 100, 25}, 0, 0, FX(0, 0, 25, 15)},
    {"NES TRI BS", {CW_TRI, 0, 1, 0, 0, 1, 0, 127}, {0, 50, 127, 10}, 0, 1, FX(0, 0, 0, 0), XP(P_TRANS + 1, -12)},
    {"CHIP CHRD", {CW_P25, 0, 0, 0, 2, 1, 0, 120}, {0, 60, 100, 30}, 0, 0, FX(0, 0, 20, 15)},
    {"PWM PAD", {CW_P50, 5, 0, 0, 0, 1, 30, 100}, {50, 60, 110, 70}, 0, 0, FX(0, 20, 20, 40)},
    {"GB PLUCK", {CW_WAVE, 7, 6, 0, 0, 1, 0, 127}, {0, 60, 100, 20}, 0, 0, FX(0, 0, 30, 15)},
    {"LASER", {CW_P12, 0, 6, -40, 0, 1, 0, 127}, {0, 60, 100, 20}, 0, 1, FX(0, 0, 30, 10)},
    {"COIN", {CW_P50, 4, 8, 0, 1, 4, 0, 127}, {0, 60, 100, 10}, 0, 1, FX(0, 0, 15, 10)},
    {"NZ HAT", {CW_METL, 0, 3, 0, 0, 1, 0, 127}, {0, 30, 0, 10}, 0, 0, FX(0, 0, 0, 5)},
    /* the Game Boy: two pulses, the wave channel, the noise */
    {"GB LEAD", {CW_P25, 0, 0, 0, 0, 1, 40, 127}, {0, 60, 100, 30}, 0, 0, FX(0, 0, 30, 15), XP(P_GLIDE + 1, 8)},
    {"GB THIN LD", {CW_P12, 1, 0, 0, 0, 1, 30, 120}, {0, 60, 95, 30}, 0, 0, FX(0, 0, 30, 15)},
    {"GB WAVBASS", {CW_WAVE, 7, 1, 0, 0, 1, 0, 110}, {0, 50, 127, 15}, 0, 1, FX(0, 0, 0, 0), XP(P_TRANS + 1, -12)},
    {"GB SUB", {CW_WAVE, 3, 1, 0, 0, 1, 0, 127}, {0, 50, 127, 15}, 0, 1, FX(0, 0, 0, 0), XP(P_TRANS + 1, -12)},
    {"GB BEEP", {CW_P50, 0, 4, 0, 0, 1, 0, 110}, {0, 40, 60, 20}, 0, 0, FX(0, 0, 25, 15)},
    {"GB ARP", {CW_P25, 0, 7, 0, 2, 1, 0, 120}, {0, 60, 100, 30}, 0, 0, FX(0, 0, 25, 15)},
    {"GB ARP MIN", {CW_P12, 0, 7, 0, 3, 2, 0, 120}, {0, 60, 100, 30}, 0, 0, FX(0, 0, 25, 15)},
    {"GB BELL", {CW_WAVE, 6, 8, 0, 0, 1, 20, 127}, {0, 60, 100, 40}, 0, 0, FX(0, 0, 30, 25)},
    {"GB PAD", {CW_WAVE, 9, 0, 0, 0, 1, 25, 110}, {45, 70, 110, 60}, 0, 0, FX(0, 20, 25, 40)},
    {"GB VOX", {CW_WAVE, 11, 0, 0, 0, 1, 45, 120}, {8, 60, 110, 35}, 0, 0, FX(0, 0, 30, 20)},
    {"GB KICK", {CW_P50, 0, 3, -50, 0, 1, 0, 127}, {0, 40, 0, 10}, 0, 0, FX(0, 0, 0, 0)},
    {"GB SNARE", {CW_NOIS, 0, 4, -6, 0, 1, 0, 120}, {0, 40, 0, 12}, 0, 0, FX(0, 0, 0, 8)},
    /* the NES */
    {"NES PLUCK", {CW_P50, 2, 5, 0, 0, 1, 0, 127}, {0, 60, 100, 25}, 0, 0, FX(0, 0, 25, 15)},
    {"NES BRASS", {CW_P25, 3, 0, 0, 0, 1, 35, 120}, {20, 60, 105, 30}, 0, 0, FX(0, 0, 20, 20)},
    {"NES ARP", {CW_P50, 0, 8, 0, 5, 2, 0, 120}, {0, 60, 100, 30}, 0, 0, FX(0, 0, 25, 15)},
    {"NES KICK", {CW_TRI, 0, 3, -60, 0, 1, 0, 127}, {0, 40, 0, 10}, 0, 0, FX(0, 0, 0, 0), XP(P_TRANS + 1, -12)},
    {"1UP", {CW_P25, 0, 10, 0, 9, 3, 0, 127}, {0, 60, 100, 15}, 0, 1, FX(0, 0, 20, 10)},
    /* the C64's pulse-width sound */
    {"SID PWM LD", {CW_P50, 5, 0, 0, 0, 1, 50, 110}, {0, 60, 105, 35}, 0, 0, FX(0, 0, 30, 20), XP(P_GLIDE + 1, 10)},
    {"SID BASS", {CW_P75, 6, 0, 0, 0, 1, 0, 90}, {0, 55, 110, 15}, 0, 1, FX(10, 0, 0, 0), XP(P_TRANS + 1, -12)},
    {"SID CHORD", {CW_P25, 6, 0, 0, 6, 1, 0, 110}, {0, 60, 100, 35}, 0, 0, FX(0, 15, 25, 20)},
    /* the arcade */
    {"JUMP", {CW_P25, 0, 5, 30, 0, 1, 0, 127}, {0, 50, 100, 10}, 0, 1, FX(0, 0, 10, 5)},
    {"POWER UP", {CW_P50, 0, 12, 6, 12, 2, 0, 127}, {0, 60, 100, 10}, 0, 1, FX(0, 0, 20, 10)},
    {"EXPLODE", {CW_NOIS, 0, 12, -20, 0, 1, 0, 110}, {0, 60, 0, 30}, 0, 0, FX(0, 0, 10, 30), XP(P_TRANS + 1, -24)},
    /* the Genesis's SN76489 PSG (as in OPN-1) */
    {"PSG LEAD", {CW_PSG, 0, 0, 0, 0, 1, 40, 127}, {0, 60, 100, 25}, 0, 0, FX(0, 0, 25, 15)},
    {"PSG BASS", {CW_PSGP, 0, 0, 0, 0, 1, 0, 110}, {0, 50, 120, 15}, 0, 1, FX(0, 0, 0, 0), XP(P_TRANS + 1, -12)},
    {"PSG ARP", {CW_PSG, 0, 0, 0, 2, 1, 0, 120}, {0, 60, 100, 30}, 0, 0, FX(0, 0, 25, 15)},
    {"PSG HAT", {CW_PSGN, 0, 3, 0, 0, 1, 0, 127}, {0, 30, 0, 10}, 0, 0, FX(0, 0, 0, 5)},
    /* the PC-98's YM2203 SSG */
    {"SSG LEAD", {CW_SSG, 0, 0, 0, 0, 1, 45, 127}, {0, 60, 105, 25}, 0, 0, FX(0, 0, 25, 20)},
    {"SSG BUZZ", {CW_SBUZ, 0, 0, 0, 0, 1, 0, 100}, {0, 60, 110, 15}, 0, 1, FX(0, 0, 0, 0), XP(P_TRANS + 1, -12)},
    {"SSG ARP", {CW_SSG, 0, 0, 0, 5, 1, 0, 120}, {0, 60, 100, 30}, 0, 0, FX(0, 0, 25, 15)},
};

static const engine_t ENG_CHIP = {
    "CHIP", {"TONE", "SEQ"},
    {
        {"WAVE", F_ENUM, 0, 13, 2, N_CWAVE, 0},
        {"DUTY", F_INT, 0, 15, 0, N_CDUTY, 0},         /* WAVE: the table (chip_desc) */
        {"ENV", F_ENUM, 0, 32, 0, N_CENV, 0},
        {"SWP", F_INT, -63, 63, 0, 0, 0},
        {"ARP", F_ENUM, 0, 15, 0, N_CARP, 0},
        {"SPD", F_INT, 1, 8, 1, 0, 0},
        {"VIB", F_PCT, 0, 127, 0, 0, 0},
        {"TONE", F_PCT, 0, 127, 127, 0, 0},
    },
    CHIP_PRESETS, sizeof(CHIP_PRESETS) / sizeof(CHIP_PRESETS[0]), 1, chip_note_on, chip_render,
    0x5FE8, {P_E0, P_E1, P_E4, P_E3}, 0, chip_amp, chip_desc,
};
