#pragma once

using namespace daisysp;

namespace chompi {

class Warble
{
  public:
    Warble() {}

    ~Warble() {}

    uint32_t vinyl_rand()
    {
        static uint32_t randval = 1;
        uint32_t        val     = (1103515245 * randval + 12345) % 2147483648;
        randval                 = val;
        return val;
    }

    void Init(float samplerate)
    {
        del_l_.Init();
        del_l_.SetDelay(10u);
        del_r_.Init();
        del_r_.SetDelay(10u);
        freq_ctrl_ = 0.f;
        mix_ = mix_target_ = 0.f;
        // controls-93 (Steve Dec 20: knob 4 right on a pad "pops and all
        // keys are silent until reboot"): every field set here. The pads'
        // warbles sit in fast RAM the start-up code doesn't zero, and the
        // wobble's position (l_) was never set, so it started as junk:
        // the delay read far off its line and a huge value went out.
        lstart_ = lend_ = l_ = 100.f;
        coeff_ = 0.f;
        xfade = xfade_target = 0.f;
        done_ = 0;
    }
    void
    Process(float in_left, float in_right, float *out_left, float *out_right)
    {
        const float dv2_31 = 4.656612873077392578125e-10;
        const float onedsr = 2.082725e-5;
        if((float)vinyl_rand() * dv2_31 < onedsr * freq_ctrl_)
        {
            lstart_ = lend_;
            // Depth scales the delay range: 1 = the full 100..980 sample
            // range (as before); 0 = a fixed 100-sample delay, so the
            // pitch doesn't vary at all.
            lend_   = 100.f + ((vinyl_rand() * dv2_31) * 880.f * depth_);
            coeff_  = (vinyl_rand() * dv2_31) * 0.0001f;
        }
        fonepole(l_, lend_, coeff_);
        del_l_.Write(in_left);
        del_r_.Write(in_right);
        del_l_.SetDelay(l_);
        del_r_.SetDelay(l_);

        daisysp::fonepole(xfade, xfade_target, .001f);
        daisysp::fonepole(mix_, mix_target_, .001f);
        *out_left  = mix_ * (del_l_.Read() - in_left)  + in_left;
        *out_right = mix_ * (del_r_.Read() - in_right) + in_right;
    }

    /** adjusts how often warbles happen. Should be above 0 */
    // controls-80 (Steve Dec 17: "yes make it deeper as you turn"): the
    // amount no longer mostly speeds the wobbles up (it was val * 30 a
    // second, mixed in at val): fully wet from a quarter on, 3 to 9
    // wobbles a second, and the depth (SetDepth) follows the amount.
    void SetFreq(float val)
    {
        mix_target_ = val * 4.f > 1.f ? 1.f : val * 4.f;
        freq_ctrl_ = val > 0.f ? 3.f + val * 7.f : .1f;
    }

    /** depth of the pitch wobble: scales the delay range. 1 = the full
        100..980 sample range (as before); 0 = no pitch variation. */
    void SetDepth(float val)
    {
        depth_ = val < 0.f ? 0.f : (val > 1.f ? 1.f : val);
    }

  private:
    static constexpr float kDefaultFreqScalar = 1.75f;
    DelayLine<float, 1024> del_l_, del_r_;
    uint8_t                done_;
    float                  lstart_, lend_, l_, coeff_;
    float                  freq_ctrl_;
    float mix_, mix_target_;
    float depth_ = 1.f; // pitch-wobble depth: scales the 100..980 delay range

    float xfade_target, xfade;
};
} // namespace chompi