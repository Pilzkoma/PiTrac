// sphere_fit.refine_ball_cone compiled: frame_analysis.refine_ball (the Canny
// circle seed) and the cone passes, for sp1_vision/cone_native.py (ctypes).
//
// Why (2026-12-04): a cone fit cost ~19 ms on the Jetson, two per tracked
// period, nearly all of it numpy's per-call overhead on arrays of a few
// dozen values. This is the same algorithm step for step; the Python modules
// stay the reference and the fallback. Kept equal to them on purpose:
// - every numpy grid as numpy builds it (np.arange's fill, np.linspace),
//   np.gradient's edges, np.median's middle mean, np.interp's periodic
//   wrap, Python's round-half-even;
// - the OpenCV calls are the ones the Python makes (same 4.5.4 library);
//   a ROI is cloned before filtering so its border is its own, as a numpy
//   view passed to cv2 is;
// - built with -ffp-contract=off: numpy rounds every operation, no FMA.
// What differs is the summation order of a few small sums and the lstsq
// solver (SVD both, not the same LAPACK routine): ~1e-12 px.
// The constants are checked against the Python modules at load
// (jlm_constants, cone_native.constants_match).

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace {

const double PI = 3.141592653589793;   // np.pi

// frame_analysis
const double REFINE_RADIAL_BAND = 0.45;
const int REFINE_MIN_EDGE_POINTS = 24;
const double REFINE_MAX_DRIFT = 0.8;
const int REFINE_ITERATIONS = 3;
const double REFINE_MAX_RADIUS_CHANGE = 0.25;
const int REFINE_ANGULAR_BINS = 72;
const double REFINE_TRIM_K = 2.5;
const int REFINE_TRIM_MIN_POINTS = 10;
// sphere_fit
const double MIN_HALF_ANGLE_RAD = 1e-4;
const int ANGULAR_RAYS = 72;
const double RAY_STEP_PX = 0.25;
const double FIRST_BAND = 0.20;
const double NEXT_BAND_PX = 3.0;
const double LIMB_STRENGTH = 0.25;
const double MAX_OUTLINE_GAP_RAD = PI;
const double CONVERGED_PX = 1.5;

const double EPS = std::numeric_limits<double>::epsilon();

// np.median of doubles: the middle value, or the mean of the two middle
// values summed from +0.0
double median(std::vector<double> x) {
    const size_t n = x.size();
    const size_t k = n / 2;
    std::nth_element(x.begin(), x.begin() + k, x.end());
    const double hi = x[k];
    if (n % 2) return 0.0 + hi;
    const double lo = *std::max_element(x.begin(), x.begin() + k);
    return (0.0 + lo + hi) / 2.0;
}

// np.linspace(start, stop, num, endpoint=False)
std::vector<double> linspace_open(double start, double stop, int num) {
    std::vector<double> y(num);
    const double step = (stop - start) / num;
    for (int i = 0; i < num; ++i) y[i] = static_cast<double>(i) * step + start;
    return y;
}

// np.arange(start, stop, step) for doubles: the length from the ceiling,
// then numpy's fill: start + i * ((start + step) - start)
std::vector<double> arange(double start, double stop, double step) {
    const double len_d = std::ceil((stop - start) / step);
    const long n = len_d > 0 ? static_cast<long>(len_d) : 0;
    std::vector<double> y(n);
    if (n == 0) return y;
    y[0] = start;
    if (n == 1) return y;
    const double second = start + step;
    y[1] = second;
    const double delta = second - start;
    for (long i = 2; i < n; ++i) y[i] = start + static_cast<double>(i) * delta;
    return y;
}

// numpy's float remainder (np.remainder / %)
double py_mod(double a, double b) {
    double mod = std::fmod(a, b);
    if (mod != 0.0) {
        if ((b < 0) != (mod < 0)) mod += b;
    } else {
        mod = std::copysign(0.0, b);
    }
    return mod;
}

// np.linalg.lstsq(A, b, rcond=None) through an SVD: the solution and the rank
// (singular values above eps * max(M, N) * s_max)
cv::Mat lstsq(const cv::Mat& A, const cv::Mat& b, int* rank) {
    cv::SVD svd(A);                 // thin: u M x N, w N, vt N x N
    const double tol = EPS * std::max(A.rows, A.cols) * svd.w.at<double>(0);
    cv::Mat utb = svd.u.t() * b;
    cv::Mat y = cv::Mat::zeros(A.cols, 1, CV_64F);
    int r = 0;
    for (int i = 0; i < svd.w.rows; ++i) {
        const double s = svd.w.at<double>(i);
        if (s > tol) {
            y.at<double>(i) = utb.at<double>(i) / s;
            ++r;
        }
    }
    if (rank) *rank = r;
    return svd.vt.t() * y;
}

struct Circle { double u, v, r; };

// frame_analysis._fit_circle
bool fit_circle(const std::vector<double>& xs, const std::vector<double>& ys, Circle* out) {
    const int n = static_cast<int>(xs.size());
    cv::Mat A(n, 3, CV_64F), b(n, 1, CV_64F);
    for (int i = 0; i < n; ++i) {
        A.at<double>(i, 0) = xs[i];
        A.at<double>(i, 1) = ys[i];
        A.at<double>(i, 2) = 1.0;
        b.at<double>(i) = xs[i] * xs[i] + ys[i] * ys[i];
    }
    cv::Mat x = lstsq(A, b, nullptr);
    const double u = x.at<double>(0) / 2.0, v = x.at<double>(1) / 2.0;
    const double radius_sq = x.at<double>(2) + u * u + v * v;
    if (!std::isfinite(radius_sq) || radius_sq <= 0.0) return false;
    *out = {u, v, std::sqrt(radius_sq)};
    return true;
}

// frame_analysis._trimmed_circle_fit
bool trimmed_circle_fit(std::vector<double> xs, std::vector<double> ys, Circle* out) {
    Circle fit{};
    bool have = false;
    for (int it = 0; it < REFINE_ITERATIONS; ++it) {
        if (!fit_circle(xs, ys, &fit)) return false;
        have = true;
        const size_t n = xs.size();
        std::vector<double> res(n), dev(n);
        for (size_t i = 0; i < n; ++i) res[i] = std::hypot(xs[i] - fit.u, ys[i] - fit.v) - fit.r;
        const double med = median(res);
        for (size_t i = 0; i < n; ++i) dev[i] = std::abs(res[i] - med);
        const double mad = median(dev);
        if (mad < 1e-9) break;
        std::vector<double> kx, ky;
        for (size_t i = 0; i < n; ++i)
            if (std::abs(res[i] - med) < REFINE_TRIM_K * mad) { kx.push_back(xs[i]); ky.push_back(ys[i]); }
        if (static_cast<int>(kx.size()) < REFINE_TRIM_MIN_POINTS) break;
        if (kx.size() == n) break;
        xs.swap(kx);
        ys.swap(ky);
    }
    if (!have) return false;
    *out = fit;
    return true;
}

// frame_analysis._outermost_per_direction: per angular bin the farthest
// point, the later one on a tie (np.lexsort is stable), in bin order
void outermost_per_direction(const std::vector<double>& xs, const std::vector<double>& ys,
                             double u, double v, std::vector<double>* ox, std::vector<double>* oy) {
    std::vector<long> best(REFINE_ANGULAR_BINS, -1);
    std::vector<double> best_d(REFINE_ANGULAR_BINS, 0.0);
    for (size_t i = 0; i < xs.size(); ++i) {
        const double dx = xs[i] - u, dy = ys[i] - v;
        const double d = std::hypot(dx, dy);
        const double angle = std::atan2(dy, dx);
        const int bin = static_cast<int>((angle + PI) / (2.0 * PI) * REFINE_ANGULAR_BINS) % REFINE_ANGULAR_BINS;
        if (best[bin] < 0 || d >= best_d[bin]) {
            best[bin] = static_cast<long>(i);
            best_d[bin] = d;
        }
    }
    ox->clear();
    oy->clear();
    for (int b = 0; b < REFINE_ANGULAR_BINS; ++b)
        if (best[b] >= 0) { ox->push_back(xs[best[b]]); oy->push_back(ys[best[b]]); }
}

bool within_seed_guards(double u, double v, double r, const Circle& fit, Circle* out) {
    if (std::hypot(fit.u - u, fit.v - v) > REFINE_MAX_DRIFT * r) return false;
    if (!((1.0 - REFINE_MAX_RADIUS_CHANGE) * r <= fit.r && fit.r <= (1.0 + REFINE_MAX_RADIUS_CHANGE) * r))
        return false;
    *out = fit;
    return true;
}

// Python's int(round(x)): round half to even
int py_round(double x) {
    const int saved = std::fegetround();
    std::fesetround(FE_TONEAREST);
    const double y = std::nearbyint(x);
    std::fesetround(saved);
    return static_cast<int>(y);
}

double median_u8(const cv::Mat& roi) {
    std::vector<double> vals;
    vals.reserve(roi.total());
    for (int y = 0; y < roi.rows; ++y) {
        const uint8_t* p = roi.ptr<uint8_t>(y);
        for (int x = 0; x < roi.cols; ++x) vals.push_back(p[x]);
    }
    return median(vals);
}

// frame_analysis.refine_ball
bool refine_ball(const cv::Mat& gray, double u, double v, double r, Circle* out) {
    const int height = gray.rows, width = gray.cols;
    const int half = py_round(r * (1.0 + REFINE_RADIAL_BAND)) + 4;
    const int x0 = std::max(0, static_cast<int>(u) - half), y0 = std::max(0, static_cast<int>(v) - half);
    const int x1 = std::min(width, static_cast<int>(u) + half + 1), y1 = std::min(height, static_cast<int>(v) + half + 1);
    if (x1 <= x0 || y1 <= y0) return false;
    cv::Mat roi = gray(cv::Rect(x0, y0, x1 - x0, y1 - y0)).clone();
    if (roi.total() == 0 || std::min(roi.rows, roi.cols) < 8) return false;
    const double med = median_u8(roi);
    cv::Mat blurred, edges;
    cv::GaussianBlur(roi, blurred, cv::Size(5, 5), 0);
    cv::Canny(blurred, edges, std::max(5.0, 0.66 * med), std::max(15.0, 1.33 * med));
    std::vector<double> xs, ys;
    for (int y = 0; y < edges.rows; ++y) {
        const uint8_t* p = edges.ptr<uint8_t>(y);
        for (int x = 0; x < edges.cols; ++x)
            if (p[x]) { xs.push_back(static_cast<double>(x) + x0); ys.push_back(static_cast<double>(y) + y0); }
    }
    if (static_cast<int>(xs.size()) < REFINE_MIN_EDGE_POINTS) return false;
    Circle c{u, v, r};
    for (int it = 0; it < REFINE_ITERATIONS; ++it) {
        std::vector<double> kx, ky;
        for (size_t i = 0; i < xs.size(); ++i) {
            const double d = std::hypot(xs[i] - c.u, ys[i] - c.v);
            if (d > c.r * (1.0 - REFINE_RADIAL_BAND) && d < c.r * (1.0 + REFINE_RADIAL_BAND)) {
                kx.push_back(xs[i]);
                ky.push_back(ys[i]);
            }
        }
        if (static_cast<int>(kx.size()) < REFINE_MIN_EDGE_POINTS) return false;
        std::vector<double> ox, oy;
        outermost_per_direction(kx, ky, c.u, c.v, &ox, &oy);
        if (static_cast<int>(ox.size()) < REFINE_TRIM_MIN_POINTS) return false;
        if (!trimmed_circle_fit(ox, oy, &c)) return false;
    }
    return within_seed_guards(u, v, r, c, out);
}

// ---- the cone passes (sphere_fit) ------------------------------------------

struct Grids {
    std::vector<double> angles, cosa, sina, cos_phi, sin_phi;
    Grids() {
        angles = linspace_open(-PI, PI, ANGULAR_RAYS);
        for (double a : angles) { cosa.push_back(std::cos(a)); sina.push_back(std::sin(a)); }
        for (double p : linspace_open(0.0, 2.0 * PI, 4 * ANGULAR_RAYS)) {
            cos_phi.push_back(std::cos(p));
            sin_phi.push_back(std::sin(p));
        }
    }
};
const Grids& grids() { static const Grids g; return g; }

// sphere_fit.bilinear at one point (img float, already float64-exact)
inline float bilinear_at(const cv::Mat& img, double mx, double my) {
    const int h = img.rows, w = img.cols;
    const double x = std::min(std::max(mx, 0.0), w - 1.0);
    const double y = std::min(std::max(my, 0.0), h - 1.0);
    const long x0 = std::min(static_cast<long>(std::floor(x)), static_cast<long>(w - 2));
    const long y0 = std::min(static_cast<long>(std::floor(y)), static_cast<long>(h - 2));
    const double fx = x - x0, fy = y - y0;
    const float* r0 = img.ptr<float>(static_cast<int>(y0));
    const float* r1 = img.ptr<float>(static_cast<int>(y0) + 1);
    const double top = static_cast<double>(r0[x0]) * (1.0 - fx) + static_cast<double>(r0[x0 + 1]) * fx;
    const double bottom = static_cast<double>(r1[x0]) * (1.0 - fx) + static_cast<double>(r1[x0 + 1]) * fx;
    return static_cast<float>(top * (1.0 - fy) + bottom * fy);
}

// sphere_fit._limb_points on the blurred ROI; r per ray
bool limb_points(const cv::Mat& blurred, double u, double v, const std::vector<double>& r, double band,
                 std::vector<double>* px, std::vector<double>* py) {
    const Grids& g = grids();
    const std::vector<double> offsets = arange(-band, band + RAY_STEP_PX, RAY_STEP_PX);
    const int n_rays = ANGULAR_RAYS, n_s = static_cast<int>(offsets.size());
    const int h = blurred.rows, w = blurred.cols;
    std::vector<double> radii(n_rays * n_s), fall(n_rays * n_s);
    std::vector<char> inside(n_rays, 1);
    std::vector<double> prof(n_s);
    for (int k = 0; k < n_rays; ++k) {
        for (int j = 0; j < n_s; ++j) {
            const double rad = std::max(1.0, r[k] + offsets[j]);
            radii[k * n_s + j] = rad;
            const double mx = u + g.cosa[k] * rad, my = v + g.sina[k] * rad;
            if (!(mx >= 0 && my >= 0 && mx <= w - 1 && my <= h - 1)) inside[k] = 0;
            prof[j] = static_cast<double>(bilinear_at(blurred, mx, my));
        }
        // -np.gradient(profiles, RAY_STEP_PX, axis=1)
        double* f = &fall[k * n_s];
        if (n_s >= 2) {
            f[0] = -((prof[1] - prof[0]) / RAY_STEP_PX);
            f[n_s - 1] = -((prof[n_s - 1] - prof[n_s - 2]) / RAY_STEP_PX);
        }
        for (int j = 1; j < n_s - 1; ++j) f[j] = -((prof[j + 1] - prof[j - 1]) / (2.0 * RAY_STEP_PX));
        if (!inside[k]) for (int j = 0; j < n_s; ++j) f[j] = 0.0;
    }
    std::vector<char> peak(n_rays * n_s, 0);
    std::vector<double> ray_max_inside;
    for (int k = 0; k < n_rays; ++k) {
        const double* f = &fall[k * n_s];
        double m = 0.0;
        for (int j = 1; j < n_s - 1; ++j) {
            const bool p = (f[j] >= f[j - 1]) && (f[j] > f[j + 1]);
            peak[k * n_s + j] = p;
            if (p) m = std::max(m, f[j]);
        }
        if (inside[k]) ray_max_inside.push_back(m);
    }
    const double typical = ray_max_inside.empty() ? 0.0 : median(ray_max_inside);
    if (typical <= 0.0) return false;
    px->clear();
    py->clear();
    for (int k = 0; k < n_rays; ++k) {
        const double* f = &fall[k * n_s];
        int col = -1;
        for (int j = n_s - 1; j >= 0; --j)
            if (peak[k * n_s + j] && f[j] >= LIMB_STRENGTH * typical) { col = j; break; }
        if (col < 0) continue;
        const double left = f[col - 1], mid = f[col], right = f[col + 1];
        const double curvature = left - 2.0 * mid + right;
        const double offset = curvature < 0.0 ? 0.5 * (left - right) / curvature : 0.0;
        const double at = radii[k * n_s] + (col + offset) * RAY_STEP_PX;
        px->push_back(u + at * g.cosa[k]);
        py->push_back(v + at * g.sina[k]);
    }
    return !px->empty();
}

// sphere_fit.limb_rays: (rays, pixels) or false
bool limb_rays(const cv::Mat& gray, const cv::Mat& K, const cv::Mat& dist, double u, double v,
               const std::vector<double>& r, double band, std::vector<cv::Vec3d>* rays,
               std::vector<cv::Point2d>* pix) {
    const int height = gray.rows, width = gray.cols;
    const double rmax = *std::max_element(r.begin(), r.end());
    const int half = static_cast<int>(std::ceil(rmax + band)) + 6;
    const int x0 = std::max(0, static_cast<int>(u) - half), y0 = std::max(0, static_cast<int>(v) - half);
    const int x1 = std::min(width, static_cast<int>(u) + half + 1), y1 = std::min(height, static_cast<int>(v) + half + 1);
    if (x1 <= x0 || y1 <= y0) return false;
    if (std::min(x1 - x0, y1 - y0) < 8) return false;
    cv::Mat roi = gray(cv::Rect(x0, y0, x1 - x0, y1 - y0)).clone();
    cv::Mat blurred8, blurred;
    cv::GaussianBlur(roi, blurred8, cv::Size(5, 5), 0);
    blurred8.convertTo(blurred, CV_32F);
    std::vector<double> ox, oy;
    if (!limb_points(blurred, u - x0, v - y0, r, band, &ox, &oy)) return false;
    if (static_cast<int>(ox.size()) < REFINE_TRIM_MIN_POINTS) return false;
    pix->clear();
    for (size_t i = 0; i < ox.size(); ++i) pix->push_back(cv::Point2d(ox[i] + x0, oy[i] + y0));
    std::vector<cv::Point2d> und;
    cv::undistortPoints(*pix, und, K, dist);
    rays->clear();
    for (const auto& p : und) {
        const double n = std::sqrt(p.x * p.x + p.y * p.y + 1.0 * 1.0);
        rays->push_back(cv::Vec3d(p.x / n, p.y / n, 1.0 / n));
    }
    return true;
}

double largest_gap(const std::vector<cv::Point2d>& pix, double u, double v) {
    std::vector<double> ang;
    for (const auto& p : pix) ang.push_back(std::atan2(p.y - v, p.x - u));
    std::sort(ang.begin(), ang.end());
    double gap = (ang[0] + 2.0 * PI) - ang.back();
    for (size_t i = 1; i < ang.size(); ++i) gap = std::max(gap, ang[i] - ang[i - 1]);
    return gap;
}

struct Cone { cv::Vec3d axis; double alpha; };

bool cone_lstsq(const std::vector<cv::Vec3d>& rays, Cone* out) {
    const int n = static_cast<int>(rays.size());
    cv::Mat A(n, 3, CV_64F), b = cv::Mat::ones(n, 1, CV_64F);
    for (int i = 0; i < n; ++i) for (int j = 0; j < 3; ++j) A.at<double>(i, j) = rays[i][j];
    int rank = 0;
    cv::Mat w = lstsq(A, b, &rank);
    if (rank < 3) return false;
    const double w0 = w.at<double>(0), w1 = w.at<double>(1), w2 = w.at<double>(2);
    const double norm = std::sqrt(w0 * w0 + w1 * w1 + w2 * w2);
    if (!std::isfinite(norm) || norm <= 1.0) return false;
    const double alpha = std::acos(1.0 / norm);
    if (alpha < MIN_HALF_ANGLE_RAD) return false;
    *out = {cv::Vec3d(w0 / norm, w1 / norm, w2 / norm), alpha};
    return true;
}

// sphere_fit.fit_cone
bool fit_cone(std::vector<cv::Vec3d> rays, Cone* out) {
    if (static_cast<int>(rays.size()) < REFINE_TRIM_MIN_POINTS) return false;
    Cone fit{};
    for (int it = 0; it < REFINE_ITERATIONS; ++it) {
        if (!cone_lstsq(rays, &fit)) return false;
        const size_t n = rays.size();
        std::vector<double> res(n), dev(n);
        for (size_t i = 0; i < n; ++i) {
            const double d = rays[i][0] * fit.axis[0] + rays[i][1] * fit.axis[1] + rays[i][2] * fit.axis[2];
            res[i] = std::acos(std::min(std::max(d, -1.0), 1.0)) - fit.alpha;
        }
        const double med = median(res);
        for (size_t i = 0; i < n; ++i) dev[i] = std::abs(res[i] - med);
        const double mad = median(dev);
        if (mad < 1e-12) break;
        std::vector<cv::Vec3d> keep;
        for (size_t i = 0; i < n; ++i) if (std::abs(res[i] - med) < REFINE_TRIM_K * mad) keep.push_back(rays[i]);
        if (static_cast<int>(keep.size()) < REFINE_TRIM_MIN_POINTS || keep.size() == n) break;
        rays.swap(keep);
    }
    *out = fit;
    return true;
}

cv::Point2d project(const cv::Mat& K, const cv::Mat& dist, const cv::Vec3d& d) {
    std::vector<cv::Point3d> obj{cv::Point3d(d[0], d[1], d[2])};
    std::vector<cv::Point2d> img;
    cv::projectPoints(obj, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), K, dist, img);
    return img[0];
}

// np.interp(x, xp, fp, period=2 pi) as numpy 1.17 computes it
std::vector<double> interp_periodic(const std::vector<double>& x, std::vector<double> xp,
                                    std::vector<double> fp, double period) {
    std::vector<double> xs(x.size());
    for (size_t i = 0; i < x.size(); ++i) xs[i] = py_mod(x[i], period);
    for (double& a : xp) a = py_mod(a, period);
    std::vector<size_t> order(xp.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return xp[a] < xp[b]; });
    std::vector<double> dx, dy;
    dx.push_back(xp[order.back()] - period);
    dy.push_back(fp[order.back()]);
    for (size_t i : order) { dx.push_back(xp[i]); dy.push_back(fp[i]); }
    dx.push_back(xp[order.front()] + period);
    dy.push_back(fp[order.front()]);
    const long n = static_cast<long>(dx.size());
    std::vector<double> out(xs.size());
    for (size_t i = 0; i < xs.size(); ++i) {
        const double xv = xs[i];
        // j: the last dx[j] <= xv
        const long j = static_cast<long>(std::upper_bound(dx.begin(), dx.end(), xv) - dx.begin()) - 1;
        if (j < 0) { out[i] = dy[0]; continue; }
        if (j >= n - 1) { out[i] = dy[n - 1]; continue; }
        if (dx[j] == xv) { out[i] = dy[j]; continue; }
        const double slope = (dy[j + 1] - dy[j]) / (dx[j + 1] - dx[j]);
        double r = slope * (xv - dx[j]) + dy[j];
        if (std::isnan(r)) {
            r = slope * (xv - dx[j + 1]) + dy[j + 1];
            if (std::isnan(r) && dy[j] == dy[j + 1]) r = dy[j];
        }
        out[i] = r;
    }
    return out;
}

// sphere_fit.predicted_outline: (u, v) and the radius per ray
void predicted_outline(const cv::Mat& K, const cv::Mat& dist, const Cone& c, double* u, double* v,
                       std::vector<double>* radii) {
    const Grids& g = grids();
    const double x = c.axis[0], y = c.axis[1], z = c.axis[2];
    double a[3] = {y * 0.0 - z * 1.0, z * 0.0 - x * 0.0, x * 1.0 - y * 0.0};
    const double an = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    for (double& e : a) e /= an;
    const double b[3] = {y * a[2] - z * a[1], z * a[0] - x * a[2], x * a[1] - y * a[0]};
    const double ca = std::cos(c.alpha), sa = std::sin(c.alpha);
    std::vector<cv::Point3d> rays;
    const size_t m = g.cos_phi.size();
    for (size_t i = 0; i < m; ++i) {
        double p[3];
        for (int k = 0; k < 3; ++k) p[k] = ca * c.axis[k] + sa * (g.cos_phi[i] * a[k] + g.sin_phi[i] * b[k]);
        rays.push_back(cv::Point3d(p[0], p[1], p[2]));
    }
    std::vector<cv::Point2d> pts;
    cv::projectPoints(rays, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), K, dist, pts);
    double su = 0.0, sv = 0.0;
    for (const auto& p : pts) { su += p.x; sv += p.y; }
    *u = su / m;
    *v = sv / m;
    std::vector<double> ang(m), rad(m);
    for (size_t i = 0; i < m; ++i) {
        ang[i] = std::atan2(pts[i].y - *v, pts[i].x - *u);
        rad[i] = std::hypot(pts[i].x - *u, pts[i].y - *v);
    }
    std::vector<size_t> order(m);
    for (size_t i = 0; i < m; ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](size_t p, size_t q) { return ang[p] < ang[q]; });
    std::vector<double> xs(m), fs(m);
    for (size_t i = 0; i < m; ++i) { xs[i] = ang[order[i]]; fs[i] = rad[order[i]]; }
    *radii = interp_periodic(g.angles, xs, fs, 2.0 * PI);
}

// sphere_fit.refine_ball_cone after its seed: the cone passes and the guards
bool cone_passes(const cv::Mat& gray, const Circle& seed, double u, double v, double r,
                 const cv::Mat& K, const cv::Mat& dist, Circle* out) {
    double ou = seed.u, ov = seed.v;
    std::vector<double> radii(ANGULAR_RAYS, seed.r);
    double band = FIRST_BAND * seed.r;
    Cone fit{};
    bool have_px = false;
    cv::Point2d centre_px;
    double moved = 0.0;
    for (int it = 0; it < REFINE_ITERATIONS; ++it) {
        std::vector<cv::Vec3d> rays;
        std::vector<cv::Point2d> pix;
        if (!limb_rays(gray, K, dist, ou, ov, radii, band, &rays, &pix)) return false;
        if (largest_gap(pix, ou, ov) >= MAX_OUTLINE_GAP_RAD) return false;
        if (!fit_cone(rays, &fit) || fit.axis[2] <= 0) return false;
        const cv::Point2d px = project(K, dist, fit.axis);
        moved = have_px ? std::hypot(px.x - centre_px.x, px.y - centre_px.y) : 0.0;
        centre_px = px;
        have_px = true;
        predicted_outline(K, dist, fit, &ou, &ov, &radii);
        band = NEXT_BAND_PX;
    }
    if (moved > CONVERGED_PX) return false;
    const double cr = K.at<double>(0, 0) * std::tan(fit.alpha);
    return within_seed_guards(u, v, r, Circle{centre_px.x, centre_px.y, cr}, out);
}

cv::Mat gray_view(const uint8_t* img, int rows, int cols, int step) {
    return cv::Mat(rows, cols, CV_8UC1, const_cast<uint8_t*>(img), static_cast<size_t>(step));
}

}  // namespace

extern "C" {

// 1: out = (u, v, r); 0: refused; -1: an OpenCV error (the caller falls back)
int jlm_refine_ball(const uint8_t* img, int rows, int cols, int step, double u, double v, double r,
                    double* out) {
    try {
        Circle c{};
        if (!refine_ball(gray_view(img, rows, cols, step), u, v, r, &c)) return 0;
        out[0] = c.u; out[1] = c.v; out[2] = c.r;
        return 1;
    } catch (const cv::Exception&) {
        return -1;
    }
}

int jlm_cone_passes(const uint8_t* img, int rows, int cols, int step, double su, double sv, double sr,
                    double u, double v, double r, const double* K9, const double* dist, int ndist,
                    double* out) {
    try {
        cv::Mat K(3, 3, CV_64F, const_cast<double*>(K9));
        cv::Mat D(1, ndist, CV_64F, const_cast<double*>(dist));
        Circle c{};
        if (!cone_passes(gray_view(img, rows, cols, step), Circle{su, sv, sr}, u, v, r, K.clone(), D.clone(), &c))
            return 0;
        out[0] = c.u; out[1] = c.v; out[2] = c.r;
        return 1;
    } catch (const cv::Exception&) {
        return -1;
    }
}

// sphere_fit.limb_rays' outline pixels (r per ray, ANGULAR_RAYS values):
// their count (at most max_n written to out_xy as x, y pairs), or -1 when
// limb_rays refuses - for the tests
int jlm_limb_pixels(const uint8_t* img, int rows, int cols, int step, double u, double v,
                    const double* r, double band, const double* K9, const double* dist, int ndist,
                    double* out_xy, int max_n) {
    try {
        cv::Mat K(3, 3, CV_64F, const_cast<double*>(K9));
        cv::Mat D(1, ndist, CV_64F, const_cast<double*>(dist));
        std::vector<double> radii(r, r + ANGULAR_RAYS);
        std::vector<cv::Vec3d> rays;
        std::vector<cv::Point2d> pix;
        if (!limb_rays(gray_view(img, rows, cols, step), K.clone(), D.clone(), u, v, radii, band, &rays, &pix))
            return -1;
        const int n = static_cast<int>(pix.size());
        for (int i = 0; i < n && i < max_n; ++i) { out_xy[2 * i] = pix[i].x; out_xy[2 * i + 1] = pix[i].y; }
        return n;
    } catch (const cv::Exception&) {
        return -2;
    }
}

// The compiled constants, in the order cone_native.CONSTANTS names them.
int jlm_constants(double* out, int n) {
    const double c[] = {REFINE_RADIAL_BAND, static_cast<double>(REFINE_MIN_EDGE_POINTS), REFINE_MAX_DRIFT,
                        static_cast<double>(REFINE_ITERATIONS), REFINE_MAX_RADIUS_CHANGE,
                        static_cast<double>(REFINE_ANGULAR_BINS), REFINE_TRIM_K,
                        static_cast<double>(REFINE_TRIM_MIN_POINTS), MIN_HALF_ANGLE_RAD,
                        static_cast<double>(ANGULAR_RAYS), RAY_STEP_PX, FIRST_BAND, NEXT_BAND_PX,
                        LIMB_STRENGTH, MAX_OUTLINE_GAP_RAD, CONVERGED_PX};
    const int m = static_cast<int>(sizeof(c) / sizeof(c[0]));
    for (int i = 0; i < m && i < n; ++i) out[i] = c[i];
    return m;
}

}  // extern "C"
