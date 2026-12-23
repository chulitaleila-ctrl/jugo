#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

// Motor monofónico TD-PSOLA: el tono y los formantes se controlan por separado.
struct VoiceShifter
{
    enum Mode { Transpose, Quantize, Robot };
    static constexpr int N = 1 << 17, M = N - 1;
    double sr = 44100;
    int maxP = 0, latency = 0;
    long long n = 0, mark = 0, lastDetect = 0;
    double ts = 0;
    float period = 220, f0 = 0, envIn = 0, envOut = 0, makeup = 1;
    std::vector<float> in[2], mono, out[2], d;

    void prepare (double rate)
    {
        sr = std::min (rate, 192000.0);
        maxP = (int) (sr / 80.0);
        latency = 4 * maxP;
        for (int c = 0; c < 2; ++c) { in[c].assign (N, 0); out[c].assign (N, 0); }
        mono.assign (N, 0); d.assign (maxP + 1, 0);
        n = 0; mark = 0; lastDetect = -100000; ts = 0; f0 = 0; period = (float) (sr / 200);
        envIn = envOut = 0; makeup = 1;
    }

    // YIN: devuelve el periodo en muestras, o 0 si no hay una nota clara
    float detect (long long centre)
    {
        const long long s = centre - maxP;
        const int minP = (int) (sr / 1000.0);
        float sum = 0; int found = 0;
        d[0] = 1;
        for (int tau = 1; tau <= maxP; ++tau)
        {
            float e = 0;
            for (int i = 0; i < maxP; i += 2)
            {
                const float x = mono[(s + i) & M] - mono[(s + i + tau) & M];
                e += x * x;
            }
            sum += e;
            d[tau] = sum > 1.0e-9f ? e * tau / sum : 1.0f;
        }
        for (int tau = std::max (2, minP); tau < maxP; ++tau)
            if (d[tau] < 0.2f)
            {
                while (tau + 1 < maxP && d[tau + 1] < d[tau]) ++tau;
                found = tau; break;
            }
        if (found == 0) return 0;
        const float a = d[found - 1], b = d[found], c = d[found + 1], den = a - 2 * b + c;
        return found + (std::abs (den) > 1.0e-9f ? 0.5f * (a - c) / den : 0.0f);
    }

    // Siguiente marca: un periodo después, alineada por correlación
    long long nextMark (long long from, int P) const
    {
        const int r = P / 5, h = P / 2;
        long long best = from + P; float bestScore = -2;
        for (long long c = from + P - r; c <= from + P + r; ++c)
        {
            float xy = 0, xx = 1.0e-9f, yy = 1.0e-9f;
            for (int k = -h; k < h; k += 3)
            {
                const float x = mono[(from + k) & M], y = mono[(c + k) & M];
                xy += x * y; xx += x * x; yy += y * y;
            }
            const float score = xy / std::sqrt (xx * yy);
            if (score > bestScore) { bestScore = score; best = c; }
        }
        return best;
    }

    static float read (const std::vector<float>& b, double pos)
    {
        const long long i = (long long) std::floor (pos);
        const float t = (float) (pos - (double) i);
        return b[i & M] + t * (b[(i + 1) & M] - b[i & M]);
    }

    // midiNote < 0 significa que no hay tecla pulsada
    void process (float& l, float& r, Mode mode, float semis, float formant, int midiNote)
    {
        in[0][n & M] = l; in[1][n & M] = r; mono[n & M] = 0.5f * (l + r);
        const long long o = n - latency;
        const double f = std::pow (2.0, formant / 12.0);

        while (ts < (double) (o + 2 * maxP))
        {
            int P = (int) period;
            while (mark + P / 2 < (long long) ts)
            {
                if (mark - lastDetect >= (long long) (sr / 200))
                {
                    const float p = detect (mark);
                    f0 = p > 0 ? (float) (sr / p) : 0.0f;
                    period = p > 0 ? p : (float) (sr / 200);
                    lastDetect = mark; P = (int) period;
                }
                mark = f0 > 0 ? nextMark (mark, P) : mark + P;
            }

            double ratio = 1.0;
            if (f0 > 0)
            {
                const double note = 69.0 + 12.0 * std::log2 (f0 / 440.0);
                double target = note + semis;
                if (mode == Quantize) target = midiNote >= 0 ? midiNote : std::round (target);
                if (mode == Robot)    target = midiNote >= 0 ? midiNote : 48.0 + std::round (semis);
                ratio = std::min (4.0, std::max (0.25, std::pow (2.0, (target - note) / 12.0)));
            }

            const double Ps = period / ratio, half = period / f;
            const float gain = (float) std::min (1.5, std::max (0.5, Ps / half));
            for (long long t = (long long) std::ceil (ts - half); t <= (long long) (ts + half); ++t)
            {
                if (t < o) continue;
                const double k = (double) t - ts;
                const float w = gain * (float) (0.5 + 0.5 * std::cos (3.14159265358979 * k / half));
                for (int c = 0; c < 2; ++c) out[c][t & M] += w * read (in[c], (double) mark + k * f);
            }
            ts += Ps;
        }

        l = r = 0;
        if (o >= 0) { l = out[0][o & M]; r = out[1][o & M]; out[0][o & M] = out[1][o & M] = 0;
            // compensa el volumen para que cambiar tono o formante no lo hunda
            const float dry = 0.5f * (in[0][o & M] + in[1][o & M]), wet = 0.5f * (l + r);
            const float k = (float) (1.0 / (0.05 * sr));
            envIn += k * (dry * dry - envIn); envOut += k * (wet * wet - envOut);
            const float goal = envOut > 1.0e-7f ? std::min (2.5f, std::max (0.5f, std::sqrt (envIn / envOut))) : 1.0f;
            makeup += k * (goal - makeup);
            l *= makeup; r *= makeup;
        }
        ++n;
    }
};
