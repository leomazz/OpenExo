/**
 * @file FsrAdaptiveRange.h
 * @brief Loaded / unloaded levels of one FSR learned while walking, and the
 *        ground-contact decision on the reading normalised by them.
 *
 * Why: the static calibration assumes that an unloaded FSR reads 0. On the
 * exo some heel sensors never go below ~3300 of 4095 in swing (preload in the
 * shoe), so with thresholds at 15-25 % of the standing level the heel looked
 * loaded all the time and no ground strike was ever detected (LOG003, LOG005,
 * LOG007: 0 strikes on the left).
 *
 * How: two envelopes per sensor, started from the static calibration
 * (unloaded level, standing level):
 *   - a new maximum / minimum is taken at once;
 *   - otherwise both relax towards the reading with time constant tau.
 * The reading is normalised as (x - min) / (max - min). Contact is a Schmitt
 * trigger on that value, with a minimum time between state changes. While the
 * range is too small (person standing still for a long time) the contact state
 * is held.
 *
 * Header-only and free of Arduino calls so that it can be tested on a PC
 * (tools/analysis/fsr_contact_replay.cpp).
 */
#ifndef FSR_ADAPTIVE_RANGE_H
#define FSR_ADAPTIVE_RANGE_H

#include <math.h>
#include <stdint.h>

class FsrAdaptiveRange
{
public:
    FsrAdaptiveRange() { reset(0.0f, 0.0f, 0.0f); }

    /**
     * @param unloaded  reading with the foot in the air (initial minimum)
     * @param loaded    reading while standing (initial maximum)
     * @param min_span  smallest max - min accepted to decide contact
     */
    void reset(float unloaded, float loaded, float min_span)
    {
        _min = unloaded;
        _max = loaded;
        _min_span = min_span;
        _have_t = false;
        _contact = false;
        _have_change = false;
        _norm = 0.0f;
        _span_ok = false;
    }

    /**
     * @param x          current reading (raw ADC for the heel, regressed value for the toe)
     * @param t_us       time stamp in microseconds (wrap-safe)
     * @param tau_s      relaxation time constant of the envelopes (s)
     * @param lo, hi     Schmitt thresholds on the normalised reading (0..1)
     * @param min_state_ms minimum time between two changes of the contact state
     * @return contact state
     */
    bool update(float x, uint32_t t_us, float tau_s, float lo, float hi, float min_state_ms)
    {
        float dt = 0.0f;
        if (_have_t) dt = (float)(uint32_t)(t_us - _t_prev_us) * 1e-6f;
        _t_prev_us = t_us;
        _have_t = true;
        if (dt < 0.0f || dt > 0.5f) dt = 0.0f;

        const float a = (tau_s > 0.0f) ? 1.0f - expf(-dt / tau_s) : 1.0f;
        if (x > _max) _max = x; else _max += a * (x - _max);
        if (x < _min) _min = x; else _min += a * (x - _min);

        const float span = _max - _min;
        _span_ok = span >= _min_span && span > 0.0f;
        if (!_span_ok) return _contact;          // hold the state

        _norm = (x - _min) / span;

        if (_have_change && (float)(uint32_t)(t_us - _t_change_us) * 1e-3f < min_state_ms)
            return _contact;

        const bool next = _contact ? (_norm > lo) : (_norm > hi);
        if (next != _contact)
        {
            _contact = next;
            _t_change_us = t_us;
            _have_change = true;
        }
        return _contact;
    }

    bool  contact()    const { return _contact; }
    float normalised() const { return _norm; }   // last (x - min) / (max - min)
    float min_level()  const { return _min; }
    float max_level()  const { return _max; }
    bool  span_ok()    const { return _span_ok; }

private:
    float _min, _max, _min_span, _norm;
    uint32_t _t_prev_us = 0, _t_change_us = 0;
    bool _have_t, _contact, _have_change, _span_ok;
};

#endif
