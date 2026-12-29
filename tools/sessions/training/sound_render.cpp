// Plays a real flight through libfpv's own synth (docs/SESSIONS.md, "Motor sound").
// Built and driven by sound_compare.py.
//
//   sound_render <sound.txt|-> <input.bin> <output.f32> [stereo]
//
// sound.txt: "gain rpm noiseRpmPower noiseAxial", then "t order level rpmPower axial" and
// "b hz q level" lines; "-" plays the generic sound. input.bin: rows of 12 float32, one per 5 ms:
// rpm x4, amps, the propeller's maxRpm, delay (s), gain, axis, air cutoff (Hz), pan, front.
// Output: 48 kHz, float32, mono unless "stereo".
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "audio/synth.h"

int main(int argc, char **argv) {
    if (argc < 4) return 1;
    fpv::MotorSound snd;
    if (std::strcmp(argv[1], "-") != 0) {
        std::ifstream f(argv[1]);
        std::string line;
        std::getline(f, line);
        std::istringstream(line) >> snd.gain >> snd.rpm >> snd.noiseRpmPower >> snd.noiseAxial;
        while (std::getline(f, line)) {
            std::istringstream s(line);
            char c = 0;
            s >> c;
            if (c == 't' && snd.tones < snd.kMaxTones) {
                auto &t = snd.tone[snd.tones++];
                s >> t.order >> t.level >> t.rpmPower >> t.axial;
            } else if (c == 'b' && snd.bands < snd.kMaxBands) {
                auto &b = snd.band[snd.bands++];
                s >> b.hz >> b.q >> b.level;
            }
        }
    }
    std::ifstream in(argv[2], std::ios::binary);
    std::ofstream out(argv[3], std::ios::binary);
    const uint32_t channels = argc > 4 ? 2 : 1, block = 240;
    fpv::AudioSynth synth;
    synth.configure(48000, channels);
    synth.setVolume(1, 1, 0);
    float r[12];
    std::vector<float> buf(block * channels);
    while (in.read((char *)r, sizeof(r))) {
        fpv::AudioParams p;
        for (int m = 0; m < 4; m++) {
            p.rpm[m] = r[m];
            p.load[m] = r[4] / 4 / 35;  // as api_present.cpp has it
        }
        p.maxRpm = r[5];
        p.sound = snd;
        p.hearing.fromPilot = 1;
        p.hearing.delay = r[6], p.hearing.gain = r[7], p.hearing.axis = r[8], p.hearing.airCutoff = r[9];
        p.hearing.pan = r[10], p.hearing.front = r[11];
        synth.setParams(p);
        synth.read(buf.data(), block);
        out.write((const char *)buf.data(), (std::streamsize)(buf.size() * sizeof(float)));
    }
    return 0;
}
