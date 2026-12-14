// Offline replay of the FSR ground-contact detection of one side with the
// firmware code (FsrAdaptiveRange.h + FsrFreeConfig.h) and Side::_check_ground_strike.
//
// stdin : records {uint32 t_us; float heel_raw; float toe_raw} (packed, 12 bytes),
//         only the samples after the static calibration
// stdout: records {uint8 heel_contact; uint8 toe_contact; uint8 ground_strike}
// args  : heel_loaded toe_loaded   (L/R_heel_fsr_loaded, L/R_toe_fsr_loaded in the log)
//
// g++ -O2 -std=c++17 -I ExoCode/src tools/analysis/fsr_contact_replay.cpp -o fsr_contact_replay
#include <cstdio>
#include <cstdlib>
#include "FsrFreeConfig.h"
#include "FsrAdaptiveRange.h"

int main(int argc, char** argv)
{
    if (argc < 3) { fprintf(stderr, "usage: %s heel_loaded toe_loaded < records\n", argv[0]); return 1; }
    const float heel_loaded = atof(argv[1]), toe_loaded = atof(argv[2]);
    FsrAdaptiveRange heel, toe;
    heel.reset(FSR_UNLOADED_ADC, heel_loaded, FSR_ADAPT_MIN_SPAN_FRAC * (heel_loaded - FSR_UNLOADED_ADC));
    toe.reset(0.0f, toe_loaded, FSR_ADAPT_MIN_SPAN_FRAC * toe_loaded);
    struct __attribute__((packed)) R { unsigned t; float h, o; } r;
    bool prev_h = false, prev_o = false;
    while (fread(&r, sizeof r, 1, stdin) == 1)
    {
        const bool h = heel.update(r.h, r.t, FSR_ADAPT_TAU_S, FSR_HEEL_CONTACT_LO, FSR_HEEL_CONTACT_HI, FSR_MIN_STATE_MS);
        const bool o = toe.update(r.o, r.t, FSR_ADAPT_TAU_S, FSR_TOE_CONTACT_LO, FSR_TOE_CONTACT_HI, FSR_MIN_STATE_MS);
        // Side::_check_ground_strike: rising edge of either FSR coming from swing
        const bool strike = !prev_h && !prev_o && ((h && !prev_h) || (o && !prev_o));
        prev_h = h; prev_o = o;
        unsigned char out[3] = { (unsigned char)h, (unsigned char)o, (unsigned char)strike };
        fwrite(out, 1, 3, stdout);
    }
    return 0;
}
