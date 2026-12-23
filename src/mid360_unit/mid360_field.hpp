// Mid-360 sensor error field: a C++ port of lidar_calib's `mid360 apply` (lcal/mid360/field.py, cli.py cmd_apply).
//
// A field is per unit: elevation, azimuth (rad) and range (m) errors, "reported minus true", as 7 families of terms:
//   br_el, br_az  per azimuth sector (12 x 30 deg) x elevation band (8), times the sweep branch (+1 rising, -1 falling)
//   ln_el         per laser line (4) x elevation band
//   ln_az, ln_rho per line
//   ln_h          per line: first azimuth harmonic of the elevation and azimuth error
//   ri            bilinear surface over range x reported intensity
// A corrected point is the reported one minus the error, in spherical coordinates of the sensor frame.
//
// A unit file of format 2 may add common terms (lcal.mid360.field.common_terms): a second correction shared by the
// 4 lines, the azimuth and elevation errors as functions of the elevation on a grid of knots,
//   azimuth   = az0(el) + az_cos(el) cos az + az_sin(el) sin az
//   elevation = el0(el) + el_cos(el) cos az + el_sin(el) sin az
// linear in the elevation between the knots and held outside them. They are evaluated at the direction the 7
// families have already corrected, and have their own range limits. Format 2 may also correct the families' angles
// farther than their range terms (Field::ang_rmax).
//
// Points must be in the sensor frame (no extrinsic in the driver) with their own time, line 0-3, reflectivity and tag.
// The sweep branch of a point is found inside its own cloud (the same line one scan-pattern revolution earlier and
// later), as lidar_calib does: one Corrector per LiDAR, clouds in time order.
//
// No ROS and no JSON here: see mid360_field_json.hpp for the loader. C++14.
//
// Build rules, for results equal to lidar_calib's to the last bit (checked against `mid360 apply` on whole
// recordings; where and how: this repository's README.md):
//   - never -ffast-math or -ffinite-math-only: NaN marks the points without a branch (refused below);
//   - -ffp-contract=off wherever the compiler may fuse a*b+c (aarch64, -march=native): fused, the field terms
//     differ in their last digit (fused_multiply_add() tells, for a warning at start).
#pragma once

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__)
#error "mid360_field.hpp: build without -ffast-math / -ffinite-math-only (NaN marks the points without a branch)"
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

namespace vitom
{
namespace mid360
{

// The model's grid: must match lcal.mid360.field (the loader checks the file's copy of it).
constexpr int kAzSectors = 12;
constexpr std::array<double, 9> kElevBands{-8.0, 0.0, 5.0, 10.0, 15.0, 22.0, 30.0, 40.0, 55.0};  // deg
constexpr int kNe = 8;
constexpr std::array<double, 10> kRiRange{0.3, 0.6, 1.0, 1.5, 2.0, 3.0, 5.0, 8.0, 13.0, 25.0};      // m
constexpr std::array<double, 9> kRiInten{0.0, 7.0, 14.0, 19.0, 25.0, 40.0, 71.0, 110.0, 150.0};
constexpr double kPeriod = 1.0 / 182.14;  // nominal azimuth revolution (s), when it cannot be measured
constexpr double kWin = 0.4e-3;           // time window of the branch partner search (s)

constexpr size_t kMaxCommonKnots = 64;

// The common terms of a unit (format 2): one value per elevation knot for each of the six terms, in rad.
struct Common
{
  std::vector<double> knots_deg;  // increasing; empty: the unit has no common terms
  std::vector<double> az0, el0, az_cos, az_sin, el_cos, el_sin;
  double rmin{0.05};                                      // corrected only inside [rmin, rmax]
  double rmax{std::numeric_limits<double>::infinity()};
  std::string created, source_sha256;  // from the unit file, when it says
  bool present() const { return !knots_deg.empty(); }
};

struct Field
{
  std::array<double, kAzSectors * kNe> br_el{}, br_az{};
  std::array<double, 4 * kNe> ln_el{};
  std::array<double, 4> ln_az{}, ln_rho{};
  std::array<double, 16> ln_h{};  // [line][el cos, el sin, az cos, az sin]
  std::array<double, kRiRange.size() * kRiInten.size()> ri{};
  double rmin{0.3}, rmax{25.0};  // corrected only inside [rmin, rmax]
  double ang_rmax{0.0};          // above rmax: the families' angles are corrected up to here (0: up to rmax)
  double cand_rmin{0.3};         // branch candidates: farther than this, tag 0
  Common common;
  // Who it belongs to (from the unit file): the scanner's serial and label, and the serial the LiDAR reports.
  std::string serial, label, lidar_serial, created, source_sha256;
  std::string format;  // of the unit file it came from
};

// One point, as the driver has it. x, y, z are corrected in place.
struct Point
{
  float x, y, z;
  double t;        // s (any epoch, the same for the whole cloud)
  double inten;    // reported reflectivity
  uint8_t line;    // 0-3
  uint8_t tag;
};

// Per-point intermediate values, for tests.
struct Debug
{
  std::vector<double> dsr, d_el, d_az, d_rho;
  std::vector<uint8_t> use;  // the families' angles are corrected
  // Format 2: the families' range is corrected, the common terms are, and their values (0 without common terms).
  std::vector<uint8_t> use_range, use_common;
  std::vector<double> dc_el, dc_az;
};

namespace detail
{

constexpr double kRad2Deg = 180.0 / M_PI;  // numpy's rad2deg: x * (180 / pi)

// Python's float % (numpy remainder): the result has the sign of the divisor.
inline double py_mod(double a, double b)
{
  double m = std::fmod(a, b);
  if (m != 0.0) {
    if ((b < 0) != (m < 0)) m += b;
  } else {
    m = std::copysign(0.0, b);
  }
  return m;
}

inline double nan_to_num(double v)
{
  if (std::isnan(v)) return 0.0;
  if (std::isinf(v)) return v > 0 ? std::numeric_limits<double>::max() : -std::numeric_limits<double>::max();
  return v;
}

struct Sph
{
  double rho, az, el;
};

inline Sph spherical(double x, double y, double z)
{
  const double rho = std::sqrt(x * x + y * y + z * z);
  const double az = std::atan2(y, x);
  // np.maximum propagates NaN; np.clip keeps NaN
  const double den = std::isnan(rho) ? rho : std::max(rho, 1e-9);
  double s = z / den;
  if (!std::isnan(s)) s = std::min(std::max(s, -1.0), 1.0);
  return {rho, az, std::asin(s)};
}

// np.searchsorted(knots, x, side="right") - 1, clipped to [0, n-2]; and the fraction inside the interval.
template <size_t N>
inline void lin_idx(double x, const std::array<double, N> & k, int & j, double & frac)
{
  const double xc = std::min(std::max(x, k[0]), k[N - 1]);
  int i = static_cast<int>(std::upper_bound(k.begin(), k.end(), xc) - k.begin()) - 1;
  j = std::min(std::max(i, 0), static_cast<int>(N) - 2);
  frac = (xc - k[j]) / (k[j + 1] - k[j]);
}

// The same for knots read from the unit file (at least two).
inline void lin_idx(double x, const std::vector<double> & k, int & j, double & frac)
{
  const size_t n = k.size();
  const double xc = std::min(std::max(x, k[0]), k[n - 1]);
  int i = static_cast<int>(std::upper_bound(k.begin(), k.end(), xc) - k.begin()) - 1;
  j = std::min(std::max(i, 0), static_cast<int>(n) - 2);
  frac = (xc - k[j]) / (k[j + 1] - k[j]);
}

// The order numpy sorts by: NaN after everything else (the driver's times are never NaN; this keeps the sort a
// strict weak ordering, and the result Python's, if they ever are).
inline bool time_less(double a, double b)
{
  return a < b || (std::isnan(b) && !std::isnan(a));
}

inline double median(std::vector<double> v)
{
  const size_t n = v.size();
  std::sort(v.begin(), v.end());
  return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

}  // namespace detail

// True when this build fuses a*b+c into one rounding (see the build rules above).
inline bool fused_multiply_add()
{
  volatile double a = 1.0 + std::ldexp(1.0, -30), b = a, c = -1.0;
  const double r = a * b + c;  // a*b = 1 + 2^-29 + 2^-60: the last term survives only without the rounding of a*b
  return r != std::ldexp(1.0, -29);
}

// One per LiDAR; not thread-safe (it keeps the revolution period and its work buffers).
class Corrector
{
public:
  explicit Corrector(Field f) : f_(std::move(f)) {}

  const Field & field() const { return f_; }
  bool period_known() const { return have_period_; }
  double period() const { return have_period_ ? period_ : kPeriod; }
  // Fixes the revolution period instead of measuring it on the first full cloud (tests).
  void set_period(double seconds)
  {
    period_ = seconds;
    have_period_ = true;
  }

  // Corrects one cloud in place (clouds of one LiDAR in time order). dbg, if given, gets the intermediate values.
  void correct(std::vector<Point> & pts, Debug * dbg = nullptr)
  {
    using namespace detail;
    const size_t n = pts.size();
    sph_.resize(n);
    cand_.assign(n, 0);
    size_t ncand = 0;
    for (size_t i = 0; i < n; ++i) {
      const Point & p = pts[i];
      sph_[i] = spherical(p.x, p.y, p.z);
      const bool fin = std::isfinite(sph_[i].rho);
      cand_[i] = fin && sph_[i].rho > f_.cand_rmin && p.tag == 0;
      ncand += cand_[i];
    }
    if (!have_period_ && ncand > 5000) {
      period_ = estimate_period(pts);
      have_period_ = true;
    }
    sweep_rate(pts, period());

    if (dbg) {
      dbg->dsr = dsr_;
      dbg->d_el.resize(n);
      dbg->d_az.resize(n);
      dbg->d_rho.resize(n);
      dbg->use.resize(n);
      dbg->use_range.resize(n);
      dbg->use_common.resize(n);
      dbg->dc_el.assign(n, 0.0);
      dbg->dc_az.assign(n, 0.0);
    }
    const double ang_rmax = f_.ang_rmax > f_.rmax ? f_.ang_rmax : f_.rmax;
    const bool has_common = f_.common.present();
    for (size_t i = 0; i < n; ++i) {
      Point & p = pts[i];
      const double r0 = sph_[i].rho;
      const bool fin = std::isfinite(r0);
      const bool use = fin && r0 >= f_.rmin && r0 <= ang_rmax;    // the families' angles
      const bool use_r = fin && r0 >= f_.rmin && r0 <= f_.rmax;   // the families' range
      const bool use_c = has_common && fin && r0 >= f_.common.rmin && r0 <= f_.common.rmax;
      if (!use && !use_c && !dbg) continue;  // Python computes the terms of every point and applies them to these only
      double d_el = 0.0, d_az = 0.0, d_rho = 0.0;
      if (use || dbg) {
        const double rho = nan_to_num(sph_[i].rho), az = nan_to_num(sph_[i].az), el = nan_to_num(sph_[i].el);
        terms(rho, az, el, dsr_[i], std::min<int>(p.line, 3), p.inten, d_el, d_az, d_rho);
      }
      double el2 = sph_[i].el - (use ? d_el : 0.0), az2 = sph_[i].az - (use ? d_az : 0.0);
      const double r2 = r0 - (use_r ? d_rho : 0.0);
      double dc_el = 0.0, dc_az = 0.0;
      if (has_common && (use_c || dbg)) common_terms(nan_to_num(az2), nan_to_num(el2), dc_el, dc_az);
      if (dbg) {
        dbg->d_el[i] = d_el;
        dbg->d_az[i] = d_az;
        dbg->d_rho[i] = d_rho;
        dbg->use[i] = use;
        dbg->use_range[i] = use_r;
        dbg->use_common[i] = use_c;
        dbg->dc_el[i] = dc_el;
        dbg->dc_az[i] = dc_az;
      }
      if (!use && !use_c) continue;
      if (use_c) {
        el2 = el2 - dc_el;
        az2 = az2 - dc_az;
      }
      p.x = static_cast<float>(r2 * std::cos(el2) * std::cos(az2));
      p.y = static_cast<float>(r2 * std::cos(el2) * std::sin(az2));
      p.z = static_cast<float>(r2 * std::sin(el2));
    }
  }

private:
  // lcal.mid360.field.estimate_period: wraps of line 0 in one cloud.
  double estimate_period(const std::vector<Point> & pts) const
  {
    using namespace detail;
    std::vector<size_t> i0;
    for (size_t i = 0; i < pts.size(); ++i)
      if (cand_[i] && std::min<int>(pts[i].line, 3) == 0) i0.push_back(i);
    if (i0.size() < 100) return kPeriod;
    std::stable_sort(i0.begin(), i0.end(), [&](size_t a, size_t b) { return time_less(pts[a].t, pts[b].t); });
    std::vector<double> a0(i0.size());
    for (size_t k = 0; k < i0.size(); ++k) a0[k] = py_mod(sph_[i0[k]].az * kRad2Deg, 360.0);
    std::vector<double> tw;
    for (size_t k = 1; k < i0.size(); ++k)
      if (std::abs(a0[k] - a0[k - 1]) > 300.0) tw.push_back(pts[i0[k]].t);
    if (tw.size() < 3) return kPeriod;
    std::vector<double> dt(tw.size() - 1);
    for (size_t k = 1; k < tw.size(); ++k) dt[k - 1] = tw[k] - tw[k - 1];
    const double p = median(dt);
    return (0.5 * kPeriod < p && p < 2.0 * kPeriod) ? p : kPeriod;
  }

  // lcal.mid360.field.sweep_rate / _sweep_change: elevation change (deg per revolution) of the same line one
  // revolution later and earlier at the same azimuth; NaN without a partner.
  void sweep_rate(const std::vector<Point> & pts, double period)
  {
    using namespace detail;
    const size_t n = pts.size();
    dsr_.assign(n, std::numeric_limits<double>::quiet_NaN());
    const int noff = static_cast<int>(std::ceil(kWin / 19.46e-6)) + 2;
    for (int ln = 0; ln < 4; ++ln) {
      idx_.clear();
      for (size_t i = 0; i < n; ++i)
        if (cand_[i] && std::min<int>(pts[i].line, 3) == ln) idx_.push_back(i);
      if (idx_.size() < 10) continue;
      // The driver's points come in time order: sort only when they do not (a stable sort changes nothing then).
      const auto earlier = [&](size_t a, size_t b) { return time_less(pts[a].t, pts[b].t); };
      if (!std::is_sorted(idx_.begin(), idx_.end(), earlier)) std::stable_sort(idx_.begin(), idx_.end(), earlier);
      const int m = static_cast<int>(idx_.size());
      t_.resize(m);
      azd_.resize(m);
      eld_.resize(m);
      for (int k = 0; k < m; ++k) {
        t_[k] = pts[idx_[k]].t;
        azd_[k] = sph_[idx_[k]].az * kRad2Deg;
        eld_[k] = sph_[idx_[k]].el * kRad2Deg;
      }
      // Azimuths from atan2 are inside [-180, 180]: then the modulo of a difference is one comparison, and the
      // points within 0.8 deg of an azimuth are in its 1-degree bin or the two beside it (see below). Anything else
      // takes the plain path, the same sums as Python one by one.
      bool fast = true;
      for (int k = 0; k < m; ++k) fast = fast && azd_[k] >= -180.0 - 1e-9 && azd_[k] <= 180.0 + 1e-9;
#ifdef MID360_FIELD_PLAIN_SEARCH  // tests: the plain path for every cloud, to compare it with Python too
      fast = false;
#endif
      if (fast) {  // the points of each azimuth bin, in time order
        bin_of_.resize(m);
        std::fill(bin_start_.begin(), bin_start_.end(), 0);
        for (int k = 0; k < m; ++k) {
          bin_of_[k] = std::min(std::max(static_cast<int>(std::floor(azd_[k] + 180.0)), 0), kBins - 1);
          ++bin_start_[bin_of_[k] + 1];
        }
        for (int b = 0; b < kBins; ++b) bin_start_[b + 1] += bin_start_[b];
        bin_data_.resize(m);
        for (int s = 0; s < 2; ++s) std::copy(bin_start_.begin(), bin_start_.end() - 1, bin_ptr_[s].begin());
        for (int k = 0; k < m; ++k) bin_data_[bin_ptr_[0][bin_of_[k]]++] = k;
        std::copy(bin_start_.begin(), bin_start_.end() - 1, bin_ptr_[0].begin());
      }
      // np.searchsorted(t, t[k] +- period): the targets never decrease with k, so each bound only moves forward.
      int jsearch[2] = {0, 0};
      for (int k = 0; k < m; ++k) {
        double des[2];
        const double ak = azd_[k];
        for (int s = 0; s < 2; ++s) {
          const double sign = s == 0 ? +1.0 : -1.0;
          const double target = t_[k] + sign * period;
          int & j = jsearch[s];
          while (j < m && t_[j] < target) ++j;
          double best_d = std::numeric_limits<double>::infinity();
          double best_e = std::numeric_limits<double>::quiet_NaN();
          // Python visits clip(j + off, 0, m - 1) for off in [-noff, noff) and keeps the first point of the smallest
          // azimuth distance among those close in time: the same indices in increasing order, the clipped repeats
          // at the ends adding nothing (a repeat is never strictly better). Those close in time are one run [qa, qb],
          // because t is sorted and the subtraction rounds monotonically: found from both ends with Python's test.
          const int q0 = std::max(j - noff, 0), q1 = std::min(j + noff - 1, m - 1);
          int qa = q0, qb = q1;
          while (qa <= q1 && !(std::abs(t_[qa] - target) < kWin)) ++qa;
          while (qb > qa && !(std::abs(t_[qb] - target) < kWin)) --qb;
          if (qa <= q1 && fast) {
            // Only a distance below 0.8 deg gives a partner, and the smallest of the run is then one of those: they
            // are all in the bin of this azimuth or the two beside it (two values less than 1 apart have floors at
            // most 1 apart). Same distance, same rounding, the first in time on a tie, as Python.
            int best_q = -1;
            for (int db = -1; db <= 1; ++db) {
              int b = bin_of_[k] + db;
              b = b < 0 ? b + kBins : (b >= kBins ? b - kBins : b);
              int & e0 = bin_ptr_[s][b];  // qa never decreases with k: each bin's start only moves forward
              const int end = bin_start_[b + 1];
              while (e0 < end && bin_data_[e0] < qa) ++e0;
              for (int e = e0; e < end && bin_data_[e] <= qb; ++e) {
                const int q = bin_data_[e];
                const double a = azd_[q] - ak + 180.0;                                  // same rounding as Python
                const double w = a >= 360.0 ? a - 360.0 : (a < 0.0 ? a + 360.0 : a);  // = py_mod(a, 360) here
                const double dd = std::abs(w - 180.0);
                if (dd < best_d || (dd == best_d && q < best_q)) {
                  best_d = dd;
                  best_q = q;
                  best_e = eld_[q];
                }
              }
            }
          } else if (qa <= q1) {
            for (int q = qa; q <= qb; ++q) {
              const double dd = std::abs(py_mod(azd_[q] - ak + 180.0, 360.0) - 180.0);
              if (dd < best_d) {
                best_d = dd;
                best_e = eld_[q];
              }
            }
          }
          des[s] = best_d < 0.8 ? (best_e - eld_[k]) * sign : std::numeric_limits<double>::quiet_NaN();
        }
        const double fw = des[0], bw = des[1];
        dsr_[idx_[k]] = (std::isfinite(fw) && std::isfinite(bw)) ? 0.5 * (fw + bw) : (std::isfinite(fw) ? fw : bw);
      }
    }
  }

  // lcal.mid360.field.point_state + field_terms for one point, in the same order of sums.
  void terms(double rho, double az, double el, double dsr, int ln, double inten, double & d_el, double & d_az,
             double & d_rho) const
  {
    using namespace detail;
    const double azd = az * kRad2Deg, eld = el * kRad2Deg;
    const double dz = nan_to_num(dsr);
    const int isec = std::min(std::max(static_cast<int>(static_cast<int64_t>((azd + 180.0) / (360.0 / kAzSectors))), 0),
                              kAzSectors - 1);
    int ie = -1;
    if (eld >= kElevBands.front() && eld < kElevBands.back()) {
      const int i = static_cast<int>(std::upper_bound(kElevBands.begin(), kElevBands.end(), eld) - kElevBands.begin()) - 1;
      ie = std::min(std::max(i, 0), kNe - 1);
    }
    const double b = (std::isfinite(dsr) && std::abs(dz) > 1.0) ? (dz > 0 ? 1.0 : (dz < 0 ? -1.0 : 0.0)) : 0.0;
    const int cell = ie >= 0 ? isec * kNe + ie : -1;

    d_el = 0.0;
    d_az = 0.0;
    d_rho = 0.0;
    d_el += cell >= 0 ? b * f_.br_el[cell] : 0.0;
    d_az += cell >= 0 ? b * f_.br_az[cell] : 0.0;
    d_el += ie >= 0 ? f_.ln_el[ln * kNe + ie] : 0.0;
    d_az += f_.ln_az[ln];
    d_rho += f_.ln_rho[ln];
    const double ca = std::cos(az), sa = std::sin(az);
    const double * V = &f_.ln_h[ln * 4];
    d_el += V[0] * ca + V[1] * sa;
    d_az += V[2] * ca + V[3] * sa;

    int jr, ji;
    double tr, ti;
    lin_idx(rho, kRiRange, jr, tr);
    lin_idx(inten, kRiInten, ji, ti);
    constexpr int ni = static_cast<int>(kRiInten.size());
    double ri = 0.0;
    for (int dr = 0; dr < 2; ++dr) {
      const double wr = dr == 0 ? 1 - tr : tr;
      for (int di = 0; di < 2; ++di) {
        const double wi = di == 0 ? 1 - ti : ti;
        ri += f_.ri[(jr + dr) * ni + ji + di] * (wr * wi);
      }
    }
    d_rho += ri;
  }

  // lcal.mid360.field.common_terms for one point, in the same order of sums.
  void common_terms(double az, double el, double & d_el, double & d_az) const
  {
    using namespace detail;
    const Common & c = f_.common;
    int j;
    double w;
    lin_idx(el * kRad2Deg, c.knots_deg, j, w);
    const auto at = [j, w](const std::vector<double> & v) { return v[j] * (1 - w) + v[j + 1] * w; };
    const double ca = std::cos(az), sa = std::sin(az);
    d_az = at(c.az0) + at(c.az_cos) * ca + at(c.az_sin) * sa;
    d_el = at(c.el0) + at(c.el_cos) * ca + at(c.el_sin) * sa;
  }

  Field f_;
  bool have_period_{false};
  double period_{kPeriod};
  std::vector<detail::Sph> sph_;
  std::vector<uint8_t> cand_;
  std::vector<double> dsr_, t_, azd_, eld_;
  std::vector<size_t> idx_;
  static constexpr int kBins = 360;  // 1-degree azimuth bins of the branch search
  std::vector<int> bin_of_, bin_data_;
  std::array<int, kBins + 1> bin_start_{};
  std::array<std::array<int, kBins>, 2> bin_ptr_{};
};

}  // namespace mid360
}  // namespace vitom
