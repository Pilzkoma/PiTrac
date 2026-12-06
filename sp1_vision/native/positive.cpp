// fast_track._scaled_positive compiled (2026-12-05): the box's positive
// image, bit for bit as numpy 1.17 computes it:
//   d = f - float32(ca) * a;  d -= float32(cb) * b;  d = maximum(d, 0)
//   top = max(percentile(d[::2, ::2], 99.9), min_top)       (linear, in double)
//   d *= float32(220 / top);  d = minimum(d, 255);  uint8(d)
// Every float32 operation is rounded on its own (build.sh: -ffp-contract=off).
// Why: the positive image was 60 % of a crop on the Jetson, all numpy passes.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {

// np.maximum(x, 0) / np.minimum(x, 255) on float32: x itself when the
// comparison holds or x is NaN (numpy's rule, keeps -0.0)
inline float np_maximum(float x, float y) { return (x >= y || std::isnan(x)) ? x : y; }
inline float np_minimum(float x, float y) { return (x <= y || std::isnan(x)) ? x : y; }

// np.percentile(x, 99.9) of numpy 1.17, interpolation 'linear', no NaN in x
double percentile_999(std::vector<float>& x) {
    const long n = static_cast<long>(x.size());
    const double q = 99.9 / 100.0;
    const double idx = q * static_cast<double>(n - 1);
    const long below = static_cast<long>(std::floor(idx));
    const long above = std::min(below + 1, n - 1);
    const double w_above = idx - static_cast<double>(below);
    const double w_below = 1.0 - w_above;
    std::nth_element(x.begin(), x.begin() + below, x.end());
    const float xb = x[below];
    float xa = xb;
    if (above != below) xa = *std::min_element(x.begin() + below + 1, x.end());
    return static_cast<double>(xb) * w_below + static_cast<double>(xa) * w_above;
}

}  // namespace

extern "C" {

// f8 / a / b point at the box's first pixel, steps in bytes; out is h x w
// contiguous. fixed_top > 0: the scale's top is given (a wide seek box
// scaled as its near box was, 2026-12-06) and no percentile is taken;
// otherwise the percentile rule above. top_out (may be null) gets the top
// used. 0 on success.
int jlm_positive_ex(const uint8_t* f8, long f_step, const float* a, long a_step, const float* b, long b_step,
                    int h, int w, double ca, double cb, double min_top, double fixed_top, uint8_t* out,
                    double* top_out) {
    if (h <= 0 || w <= 0) {
        if (top_out) *top_out = fixed_top > 0.0 ? fixed_top : min_top;
        return 0;
    }
    const bool sampling = !(fixed_top > 0.0);
    const float caf = static_cast<float>(ca), cbf = static_cast<float>(cb);
    std::vector<float> d(static_cast<size_t>(h) * w);
    std::vector<float> sample;
    if (sampling) sample.reserve(static_cast<size_t>((h + 1) / 2) * ((w + 1) / 2));
    for (int y = 0; y < h; ++y) {
        const uint8_t* fr = f8 + y * f_step;
        const float* ar = reinterpret_cast<const float*>(reinterpret_cast<const char*>(a) + y * a_step);
        const float* br = reinterpret_cast<const float*>(reinterpret_cast<const char*>(b) + y * b_step);
        float* dr = &d[static_cast<size_t>(y) * w];
        for (int x = 0; x < w; ++x) {
            const float ta = caf * ar[x];
            float v = static_cast<float>(fr[x]) - ta;
            const float tb = cbf * br[x];
            v = v - tb;
            v = np_maximum(v, 0.0f);
            dr[x] = v;
        }
        if (sampling && y % 2 == 0)
            for (int x = 0; x < w; x += 2) sample.push_back(dr[x]);
    }
    const double top = sampling ? std::max(percentile_999(sample), min_top) : fixed_top;
    if (top_out) *top_out = top;
    const float scale = static_cast<float>(220.0 / top);
    for (size_t i = 0; i < d.size(); ++i) {
        float v = d[i] * scale;
        v = np_minimum(v, 255.0f);
        out[i] = static_cast<uint8_t>(v);
    }
    return 0;
}

// the box scaled by its own percentile (the original entry point)
int jlm_positive(const uint8_t* f8, long f_step, const float* a, long a_step, const float* b, long b_step,
                 int h, int w, double ca, double cb, double min_top, uint8_t* out) {
    return jlm_positive_ex(f8, f_step, a, a_step, b, b_step, h, w, ca, cb, min_top, 0.0, out, nullptr);
}

}  // extern "C"
