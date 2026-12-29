// The aircraft's own sound (26 Dec 2026, air9), included inside namespace heli by heli.hpp. Synthesized, no assets, no pak:
// the shipped game has no rotor, propeller or turboprop cue, and the base truck's diesel is wrong for all three.
//   ROTOR      air15 (the user: "like beating meat"): no thumps. Air pushed round by four blades: noise between 150 and 500 Hz that swells smoothly
//              with every blade (190 rpm x 4 = 12.7 a second), a soft hum under it, and two turbines' whine clearly over it
//   PISTON     air15 (half as loud, no buzz): six cylinders at 3 firings a revolution as a few smooth harmonics that open up with power, a soft propeller
//   TURBOPROP  air10: propeller hum, the 80 Hz blade pass and its overtones from two sides that drift slowly in and out of step, a low
//              rumble, a faint turbine. No hiss: that is what made it a jet
// Every machine makes it from what it sees (rotor / propeller speed, rpm, positions), so bystanders hear it too.
// The craft nearest to the camera, up to 3, are mixed to stereo and streamed through waveOut (explore_detector.hpp's recipe).
// shortcut: it plays on this machine's default output, outside the game's volume sliders ([Sound] SynthVolume, CabinVolume).
#pragma once
namespace snd {
enum { ROTOR, PISTON, TURBOPROP };
static const int SR = 44100, BLK = 882, NV = 3;   // 20 ms blocks
static double kMaster = 0.8, kCabin = 0.5;
struct Src { uintptr_t key = 0; int type = 0; double rot = 0 /* rotor / propeller speed, 0..1 */, rpm = 0 /* engine, real rpm */, load = 0,
             dist = 1e9 /* m */, pan = 0 /* -1 left .. 1 right */, dop = 1; bool inside = false; };
static std::mutex mx; static std::vector<Src> feed; static ULONGLONG feedAt = 0; static volatile bool open_ = false, muted = false;

// air10: gone by kReach metres (ROTOR, PISTON, TURBOPROP), the usual 1/distance before that
static const double kReach[3] = {1050, 800, 950};
static double gainAt(double d, int type) { return 18.0 / (18.0 + (std::max)(d - 10, 0.0)) * (1 - smooth01((d / kReach[type] - 0.35) / 0.65)); }

struct Voice {
    Src s; double gain = 0, rot = 0, rpm = 0, load = 0, whine = 0, dist = 50, pan = 0, dop = 1, in = 0, lp1 = 0, lp2 = 0, n1 = 0, n2 = 0;
    double ph[6] = {0, 0.31, 0.57, 0.83, 0, 0}, wp[3] = {0, 0, 0}; uint32_t rng = 777;
    double was = 0, hit = 0.9, air = 0, air2 = 0, wash = 0, w1 = 0, w2 = 0, drift = 0; int blade = 0;
    double noise() { rng = rng * 1664525u + 1013904223u; return (double)(int32_t)rng / 2147483648.0; }
    void block(float* out, bool on) {   // adds BLK stereo frames
        const double TAU = 6.283185307179586, k = 1 - exp(-1 / (0.10 * SR)), kw = 1 - exp(-1 / (2.5 * SR));
        for (int i = 0; i < BLK; i++) {
            gain += ((on ? 1.0 : 0.0) - gain) * k; rot += (s.rot - rot) * k; rpm += (s.rpm - rpm) * k; load += (s.load - load) * k;
            dist += (s.dist - dist) * k; pan += (s.pan - pan) * k; dop += (s.dop - dop) * k; in += ((s.inside ? 1.0 : 0.0) - in) * k;
            const bool turbine = s.type != PISTON;
            whine += ((turbine && rpm > 300 ? 0.55 + 0.45 * (std::min)(rpm / 2800, 1.0) : 0.0) - whine) * kw;   // the core spools on its own
            const double w = noise(); n1 += 0.10 * (w - n1); n2 += 0.45 * (w - n2);
            double x = 0;
            auto step = [&](int j, double hz) { ph[j] += hz * dop / SR; if (ph[j] >= 1) ph[j] -= 1; return ph[j]; };
            if (s.type == ROTOR) {
                const double p = step(0, 12.7 * rot * (1 + 0.012 * drift)); drift += (w - drift) * 0.00002;
                static const double each[4] = {1, 0.93, 0.98, 0.9};                             // four blades, nearly alike
                if (p < was) blade = (blade + 1) & 3; was = p; hit += (each[blade] - hit) * 0.002;
                const double r2 = 0.58 * rot * rot, push = 0.55 + 0.45 * load, swell = 0.5 - 0.5 * cos(TAU * p), beat = swell * swell * hit;
                air += 0.068 * (w - air); air2 += 0.021 * (air - air2); wash += 0.02 * (w - wash);  // noise between ~150 and ~500 Hz, and the low rush under it
                x += r2 * push * (2.3 * (air - air2) * (0.40 + 0.60 * beat) + 0.42 * wash * (0.6 + 0.4 * beat));
                for (int n = 4; n <= 8; n += 2) x += r2 * push * (0.040 * 4 / n) * sin(TAU * n * p + n);   // 51, 76, 101 Hz
            } else if (s.type == PISTON) {
                const double c = step(0, rpm / 120), run = smooth01((rpm - 60) / 300), open = 0.6 + 0.4 * load;   // c: one engine cycle, two turns, six firings
                double e = 0.20 * sin(TAU * 3 * c + 1);                                          // the two banks are not quite alike
                for (int n = 1; n <= 8; n++) e += (n == 1 ? 1 : open) * pow(n, load - 0.3 > 0 ? -1.3 : -0.8 - 0.5 * load / 0.3) * sin(TAU * 6 * n * c + 0.7 * n * n);
                x += run * (0.075 + 0.055 * load) * e;
                const double p = step(1, 93 * rot);                                              // two blades at 2800 rpm
                wash += 0.03 * (w - wash);
                for (int n = 1; n <= 4; n++) x += rot * rot * (0.03 + 0.06 * load) * pow(n, -1.4) * sin(TAU * n * p + 0.4 * n * n);
                x += rot * rot * (0.10 + 0.22 * load) * wash;
                air2 += 0.0142 * (x - air2); x -= air2;                                          // nothing under ~90 Hz: a 35 Hz idle is pressure on the ears, not a sound
            } else {
                static const double det[2] = {1, 1.0045}, lev[11] = {0, 1, 0.66, 0.42, 0.27, 0.18, 0.12, 0.085, 0.06, 0.04, 0.03};
                wash += 0.012 * (w - wash); drift += (w - drift) * 0.00002;                    // the governors hunt a little, slowly
                const double push = 0.4 + 0.6 * load;
                for (int j = 0; j < 2; j++) {
                    const double p = step(j, 80 * rot * det[j] * (1 + (j ? 0.6 : -0.6) * drift));
                    for (int n = 1; n < 11; n++) x += 0.15 * rot * rot * lev[n] * (n > 2 ? push : 0.5 + 0.5 * push) * sin(TAU * (n * p + 0.13 * n * n));
                }
                x += rot * rot * (0.45 * wash + 0.10 * push * n1);
            }
            if (whine > 0.001) {
                // breath around the turbine's note (a narrow band of noise) and only a trace of the note itself
                const double f0 = (s.type == ROTOR ? 2100 : 1150) * (0.55 + 0.45 * whine) * dop, g = 2 * sin(3.141592653589793 * f0 / SR), v = s.type == ROTOR ? 1 : 0.8; const bool jet = s.type == ROTOR;
                w1 += g * w2; const double hp = w - w1 - 0.06 * w2; w2 += g * hp;
                wp[0] = fmod(wp[0] + f0 * (1 + 0.002 * n1) / SR, 1.0);
                if (jet) { wp[1] = fmod(wp[1] + 1.5 * f0 * (1 + 0.003 * n2) / SR, 1.0); wp[2] = fmod(wp[2] + 1.013 * f0 * (1 + 0.002 * n1) / SR, 1.0); }   // two engines, a little apart
                x += v * whine * whine * (jet ? 0.0018 * w2 + 0.014 * sin(TAU * wp[0]) + 0.010 * sin(TAU * wp[2]) + 0.006 * sin(TAU * wp[1]) : 0.0030 * w2 + 0.005 * sin(TAU * wp[0]));
            }
            // the air (and the cabin wall) take the highs; distance takes the level
            const double fc = (11000 / (1 + pow(dist / 80, 1.3))) * (1 - in) + (s.type == ROTOR ? 2000 : 900) * in, soft = s.type == PISTON ? (std::min)(fc, 900 + 1700 * load) : fc, a = 1 - exp(-TAU * soft / SR);
            lp1 += a * (x - lp1); lp2 += a * (lp1 - lp2);
            const double g = gain * (gainAt(dist, s.type) * (1 - in) + kCabin * in), pn = pan * 0.7 * (1 - in);
            out[2 * i] += (float)(lp2 * g * sqrt(0.5 * (1 - pn)) * 1.41421); out[2 * i + 1] += (float)(lp2 * g * sqrt(0.5 * (1 + pn)) * 1.41421);
        }
    }
};
struct Mixer {
    Voice v[NV];
    void block(short* out, const std::vector<Src>& in, double master) {
        float mix[2 * BLK] = {0}; bool used[NV] = {false};
        for (auto& s : in) {
            int at = -1;
            for (int j = 0; j < NV; j++) if (v[j].s.key == s.key) at = j;
            for (int j = 0; at < 0 && j < NV; j++) if (v[j].gain < 0.002 && !used[j]) { v[j] = Voice{}; v[j].dist = s.dist; v[j].pan = s.pan; v[j].in = s.inside; v[j].rot = s.rot; v[j].rpm = s.rpm; at = j; }
            if (at >= 0) { v[at].s = s; used[at] = true; }
        }
        for (int j = 0; j < NV; j++) if (used[j] || v[j].gain >= 0.002) v[j].block(mix, used[j]);
        for (int i = 0; i < 2 * BLK; i++) out[i] = (short)(32000 * tanh(1.7 * master * mix[i]));
    }
};

static DWORD WINAPI run(LPVOID) {
    static Mixer mixer; HWAVEOUT h = nullptr; WAVEHDR hdr[4] = {}; static short buf[4][2 * BLK]; ULONGLONG quiet = 0; double level = 0;
    while (!api->stopping()) {
        std::vector<Src> in; bool fresh;
        { std::lock_guard<std::mutex> g(mx); fresh = GetTickCount64() - feedAt < 400; if (fresh) in = feed; }   // a stopped tick = menu, loading, pause
        if (!in.empty() && !h) {
            WAVEFORMATEX wf = {WAVE_FORMAT_PCM, 2, (DWORD)SR, (DWORD)SR * 4, 4, 16, 0};
            if (waveOutOpen(&h, WAVE_MAPPER, &wf, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR) { h = nullptr; MT_LOG("aircraft sound: no audio device -- silent"); Sleep(5000); continue; }
            for (int b = 0; b < 4; b++) { hdr[b] = {}; hdr[b].lpData = (LPSTR)buf[b]; hdr[b].dwBufferLength = sizeof buf[b]; waveOutPrepareHeader(h, &hdr[b], sizeof hdr[b]); hdr[b].dwFlags |= WHDR_DONE; }
            open_ = true; MT_LOG("aircraft sound: on (synthesized, %zu craft near)", in.size());
        }
        if (!h) { Sleep(50); continue; }
        for (int b = 0; b < 4; b++) {
            if (!(hdr[b].dwFlags & WHDR_DONE)) continue;
            level += ((muted ? 0.0 : 1.0) - level) * 0.25;
            mixer.block(buf[b], in, kMaster * level);
            hdr[b].dwFlags &= ~WHDR_DONE;
            waveOutWrite(h, &hdr[b], sizeof hdr[b]);
        }
        if (!in.empty()) quiet = 0; else if (!quiet) quiet = GetTickCount64();
        if (quiet && GetTickCount64() - quiet > 2000) {
            waveOutReset(h); for (int b = 0; b < 4; b++) waveOutUnprepareHeader(h, &hdr[b], sizeof hdr[b]);
            waveOutClose(h); h = nullptr; quiet = 0; open_ = false; MT_LOG("aircraft sound: off");
        }
        Sleep(5);
    }
    if (h) { waveOutReset(h); for (int b = 0; b < 4; b++) waveOutUnprepareHeader(h, &hdr[b], sizeof hdr[b]); waveOutClose(h); }
    return 0;
}

// ---- offline: samples for the ear, and their check ----
template <class F> static double render(const char* path, double secs, F at) {   // at(t) -> Src; returns the rms, -1 if a sample jumps (a click)
    Mixer m; std::vector<short> all; short b[2 * BLK];
    for (double t = 0; t < secs; t += (double)BLK / SR) { Src s = at(t); s.key = 1; m.block(b, {s}, 0.8); all.insert(all.end(), b, b + 2 * BLK); }
    double e = 0; int worst = 0;
    for (size_t i = 0; i < all.size(); i++) { e += (double)all[i] * all[i]; if (i >= 2) worst = (std::max)(worst, abs(all[i] - all[i - 2])); }
    if (path) if (FILE* f = fopen(path, "wb")) {
        const uint32_t n = (uint32_t)(all.size() * 2), r = n + 36, sr = SR, br = SR * 4, sixteen = 16; const uint16_t pcm = 1, ch = 2, al = 4, bits = 16;
        fwrite("RIFF", 1, 4, f); fwrite(&r, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f); fwrite(&sixteen, 4, 1, f); fwrite(&pcm, 2, 1, f); fwrite(&ch, 2, 1, f);
        fwrite(&sr, 4, 1, f); fwrite(&br, 4, 1, f); fwrite(&al, 2, 1, f); fwrite(&bits, 2, 1, f); fwrite("data", 1, 4, f); fwrite(&n, 4, 1, f); fwrite(all.data(), 2, all.size(), f); fclose(f);
    }
    return worst > 16000 ? -1 : sqrt(e / all.size());
}
// a whole run: start, idle, full, shutdown (outside at 15 m or in the cabin), and a fly-by at 60 m/s passing 40 m away
static Src cycle(int type, bool inside, double t) {
    Src s; s.type = type; s.inside = inside; s.dist = inside ? 2 : 15;
    const double idle = type == ROTOR ? 0.6 : type == PISTON ? 0.22 : 0.3, up = type == PISTON ? 1.5 : 5, down = type == PISTON ? 2 : 7;
    const double p = smooth01((t - 9) / 3) * (1 - smooth01((t - 17) / 2));   // the lever
    const double on = clampd((t - 1.5) / up, 0, 1) * (1 - clampd((t - 20) / down, 0, 1));
    s.rot = on * (idle + (1 - idle) * p); s.load = p;
    s.rpm = t < 0.3 ? 0 : t < 1.5 ? 180 : t > 20 ? (std::max)(0.0, 700 - 500 * (t - 20)) : 700 + 2100 * p;
    return s;
}
static Src flyby(int type, double t) {
    Src s; s.type = type; s.rot = 1; s.rpm = 2500; s.load = 0.7;
    const double x = (t - 8) * 60, d = sqrt(x * x + 40 * 40); s.dist = d; s.pan = x / d; s.dop = 1 / (1 + 60 * x / d / 343); return s;
}
static int selfTest(const char* dir) {
    static const char* nm[] = {"helicopter", "cessna", "airliner"};
    for (int k = 0; k < 3; k++) {
        std::string p = dir ? std::string(dir) + "\\BT_air15_sound_" + nm[k] : "";
        auto file = [&](const char* w) { return p + w + ".wav"; };
        const double o = render(dir ? file("_outside").c_str() : nullptr, 28, [&](double t) { return cycle(k, false, t); }),
                     c = render(dir ? file("_cabin").c_str() : nullptr, 28, [&](double t) { return cycle(k, true, t); }),
                     f = render(dir ? file("_flyby").c_str() : nullptr, 16, [&](double t) { return flyby(k, t); }),
                     off = render(nullptr, 1, [&](double) { Src s; s.type = k; s.dist = 10; return s; }),
                     far_ = render(nullptr, 2, [&](double) { Src s = cycle(k, false, 14); s.dist = 500; return s; }),
                     gone = render(nullptr, 2, [&](double) { Src s = cycle(k, false, 14); s.dist = kReach[k]; return s; });
        printf("sound %-10s rms outside %.0f, cabin %.0f, fly-by %.0f, at 500 m %.0f, at its reach %.1f, engine off %.1f\n", nm[k], o, c, f, far_, gone, off);
        if (!(o > 700 && c > 200 && c < 0.7 * o && f > 300 && far_ > 2 && far_ < 0.12 * o && gone < 1 && off < 2)) return 1 + k;
    }
    return 0;
}
}  // namespace snd
