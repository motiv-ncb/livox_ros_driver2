// Loads a Mid-360 unit file (one LiDAR's field as lidar_calib fits it, laid out after lidar_calib's XT-32 unit
// files) with rapidjson, the JSON library the Livox driver and SDK already ship. The file's copy of the model's grid
// must match the one compiled in. Two formats:
//   lidar_calib/mid360-unit/1  the 7 families;
//   lidar_calib/mid360-unit/2  the same, and either or both of field.common (the common terms, on their own
//                              elevation knots) and field.apply.angular_rmax_m (the families' angles are corrected
//                              up to this range, their range terms only up to rmax_m).
#pragma once

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "mid360_field.hpp"
#include "rapidjson/document.h"

namespace vitom
{
namespace mid360
{

namespace detail
{

template <size_t N>
inline bool read_array(const rapidjson::Value & obj, const char * key, std::array<double, N> & out, std::string & err)
{
  if (!obj.HasMember(key) || !obj[key].IsArray() || obj[key].Size() != N) {
    err = std::string("'") + key + "' must be an array of " + std::to_string(N) + " numbers";
    return false;
  }
  for (rapidjson::SizeType i = 0; i < N; ++i) {
    if (!obj[key][i].IsNumber()) {
      err = std::string("'") + key + "' holds a non-number";
      return false;
    }
    out[i] = obj[key][i].GetDouble();
  }
  return true;
}

// Larger than any real unit's error by an order of magnitude (Parrot-20: 1.9 mrad, 55 mm): a file beyond them is
// damaged or in other units.
constexpr double kMaxAngle = 0.02;  // rad
constexpr double kMaxRange = 0.3;   // m

template <size_t N>
inline bool read_values(const rapidjson::Value & obj, const char * key, std::array<double, N> & out, double limit,
                        std::string & err)
{
  if (!read_array(obj, key, out, err)) return false;
  for (double v : out) {
    if (!(std::abs(v) <= limit)) {
      err = std::string("'") + key + "' holds " + std::to_string(v) + ", beyond what a unit can have (" +
            std::to_string(limit) + ")";
      return false;
    }
  }
  return true;
}

// One term of the common terms: as many numbers as knots, each a possible angle.
inline bool read_common_term(const rapidjson::Value & obj, const char * key, size_t n, std::vector<double> & out,
                             std::string & err)
{
  if (!obj.HasMember(key) || !obj[key].IsArray() || obj[key].Size() != n) {
    err = std::string("common '") + key + "' must be an array of " + std::to_string(n) + " numbers (one per knot)";
    return false;
  }
  out.resize(n);
  for (rapidjson::SizeType i = 0; i < n; ++i) {
    if (!obj[key][i].IsNumber()) {
      err = std::string("common '") + key + "' holds a non-number";
      return false;
    }
    out[i] = obj[key][i].GetDouble();
    if (!(std::abs(out[i]) <= kMaxAngle)) {
      err = std::string("common '") + key + "' holds " + std::to_string(out[i]) + ", beyond what a unit can have (" +
            std::to_string(kMaxAngle) + ")";
      return false;
    }
  }
  return true;
}

// field.common of a format 2 file.
inline bool read_common(const rapidjson::Value & c, Common & out, std::string & err)
{
  if (!c.IsObject() || !c.HasMember("elevation_knots_deg") || !c["elevation_knots_deg"].IsArray() ||
      !c.HasMember("values") || !c["values"].IsObject() || !c.HasMember("apply") || !c["apply"].IsObject()) {
    err = "'common' needs 'elevation_knots_deg', 'values' and 'apply'";
    return false;
  }
  const auto & k = c["elevation_knots_deg"];
  if (k.Size() < 2 || k.Size() > kMaxCommonKnots) {
    err = "common 'elevation_knots_deg' must hold 2 to " + std::to_string(kMaxCommonKnots) + " knots";
    return false;
  }
  out.knots_deg.resize(k.Size());
  for (rapidjson::SizeType i = 0; i < k.Size(); ++i) {
    if (!k[i].IsNumber()) {
      err = "common 'elevation_knots_deg' holds a non-number";
      return false;
    }
    out.knots_deg[i] = k[i].GetDouble();
    // also false for NaN
    if (!(out.knots_deg[i] >= -90.0 && out.knots_deg[i] <= 90.0) || (i > 0 && !(out.knots_deg[i] > out.knots_deg[i - 1]))) {
      err = "common 'elevation_knots_deg' must increase, inside [-90, 90] deg";
      return false;
    }
  }
  const size_t n = out.knots_deg.size();
  const auto & v = c["values"];
  if (v.MemberCount() != 6) {
    err = "common 'values' must be exactly az0, el0, az_cos, az_sin, el_cos, el_sin";
    return false;
  }
  if (!read_common_term(v, "az0", n, out.az0, err) || !read_common_term(v, "el0", n, out.el0, err) ||
      !read_common_term(v, "az_cos", n, out.az_cos, err) || !read_common_term(v, "az_sin", n, out.az_sin, err) ||
      !read_common_term(v, "el_cos", n, out.el_cos, err) || !read_common_term(v, "el_sin", n, out.el_sin, err)) {
    return false;
  }
  const auto & a = c["apply"];
  if (!a.HasMember("rmin_m") || !a["rmin_m"].IsNumber()) {
    err = "missing common apply 'rmin_m'";
    return false;
  }
  out.rmin = a["rmin_m"].GetDouble();
  out.rmax = std::numeric_limits<double>::infinity();
  if (a.HasMember("rmax_m")) {
    if (!a["rmax_m"].IsNumber()) {
      err = "common apply 'rmax_m' is not a number";
      return false;
    }
    out.rmax = a["rmax_m"].GetDouble();
  }
  if (!(out.rmin >= 0.0 && out.rmin < out.rmax)) {
    err = "common 'apply' ranges make no sense";
    return false;
  }
  if (c.HasMember("created") && c["created"].IsString()) out.created = c["created"].GetString();
  if (c.HasMember("source_sha256") && c["source_sha256"].IsString()) out.source_sha256 = c["source_sha256"].GetString();
  return true;
}

inline bool same_number(const rapidjson::Value & g, const char * key, double expect, std::string & err)
{
  if (!g.HasMember(key) || !g[key].IsNumber() || g[key].GetDouble() != expect) {
    err = std::string("grid '") + key + "' differs from this version's model";
    return false;
  }
  return true;
}

template <size_t N>
inline bool same_grid(const rapidjson::Value & g, const char * key, const std::array<double, N> & expect, std::string & err)
{
  std::array<double, N> got{};
  if (!read_array(g, key, got, err)) return false;
  if (got != expect) {
    err = std::string("grid '") + key + "' differs from this version's model";
    return false;
  }
  return true;
}

}  // namespace detail

// Returns false and an error message when the file is not a field this code can apply.
inline bool load_field(const std::string & path, Field & f, std::string & err)
{
  std::ifstream in(path);
  if (!in) {
    err = "cannot open " + path;
    return false;
  }
  std::stringstream ss;
  ss << in.rdbuf();
  rapidjson::Document d;
  d.Parse<rapidjson::kParseFullPrecisionFlag>(ss.str().c_str());
  if (d.HasParseError() || !d.IsObject()) {
    err = path + ": not valid JSON";
    return false;
  }
  const std::string format = d.HasMember("format") && d["format"].IsString() ? d["format"].GetString() : "";
  if (format != "lidar_calib/mid360-unit/1" && format != "lidar_calib/mid360-unit/2") {
    err = path + ": not a Mid-360 unit file (format lidar_calib/mid360-unit/1 or /2)";
    return false;
  }
  const bool format2 = format == "lidar_calib/mid360-unit/2";
  f.format = format;
  if (!d.HasMember("unit") || !d["unit"].IsObject() || !d.HasMember("field") || !d["field"].IsObject()) {
    err = path + ": missing 'unit' or 'field'";
    return false;
  }
  const auto & u = d["unit"];
  for (const char * k : {"serial", "label", "lidar_serial"}) {
    if (!u.HasMember(k) || !u[k].IsString()) {
      err = path + ": missing unit '" + k + "'";
      return false;
    }
  }
  f.serial = u["serial"].GetString();
  f.label = u["label"].GetString();
  f.lidar_serial = u["lidar_serial"].GetString();
  if (f.lidar_serial.empty()) {
    err = path + ": empty unit 'lidar_serial' (the serial the LiDAR reports: the driver checks it)";
    return false;
  }
  const auto & fd = d["field"];
  for (const char * k : {"created", "source_sha256"}) {
    if (!fd.HasMember(k) || !fd[k].IsString()) {
      err = path + ": missing field '" + k + "'";
      return false;
    }
  }
  f.created = fd["created"].GetString();
  f.source_sha256 = fd["source_sha256"].GetString();
  if (!fd.HasMember("grid") || !fd["grid"].IsObject() || !fd.HasMember("values") || !fd["values"].IsObject() ||
      !fd.HasMember("apply") || !fd["apply"].IsObject()) {
    err = path + ": missing field 'grid', 'values' or 'apply'";
    return false;
  }
  const auto & g = fd["grid"];
  if (!g.HasMember("az_sectors") || !g["az_sectors"].IsInt() || g["az_sectors"].GetInt() != kAzSectors) {
    err = path + ": grid 'az_sectors' differs from this version's model";
    return false;
  }
  if (!detail::same_grid(g, "elevation_bands_deg", kElevBands, err) ||
      !detail::same_grid(g, "ri_range_knots_m", kRiRange, err) ||
      !detail::same_grid(g, "ri_intensity_knots", kRiInten, err) ||
      !detail::same_number(g, "period_s", kPeriod, err) || !detail::same_number(g, "branch_window_s", kWin, err)) {
    err = path + ": " + err;
    return false;
  }
  const auto & v = fd["values"];
  using detail::kMaxAngle;
  using detail::kMaxRange;
  if (!detail::read_values(v, "br_el", f.br_el, kMaxAngle, err) || !detail::read_values(v, "br_az", f.br_az, kMaxAngle, err) ||
      !detail::read_values(v, "ln_el", f.ln_el, kMaxAngle, err) || !detail::read_values(v, "ln_az", f.ln_az, kMaxAngle, err) ||
      !detail::read_values(v, "ln_rho", f.ln_rho, kMaxRange, err) || !detail::read_values(v, "ln_h", f.ln_h, kMaxAngle, err) ||
      !detail::read_values(v, "ri", f.ri, kMaxRange, err)) {
    err = path + ": " + err;
    return false;
  }
  const auto & a = fd["apply"];
  for (const char * k : {"rmin_m", "rmax_m", "candidate_rmin_m"}) {
    if (!a.HasMember(k) || !a[k].IsNumber()) {
      err = path + ": missing apply '" + k + "'";
      return false;
    }
  }
  f.rmin = a["rmin_m"].GetDouble();
  f.rmax = a["rmax_m"].GetDouble();
  f.cand_rmin = a["candidate_rmin_m"].GetDouble();
  if (!(f.rmin >= 0.0 && f.rmin < f.rmax && f.cand_rmin >= 0.0)) {
    err = path + ": 'apply' ranges make no sense";
    return false;
  }
  // What format 2 adds. A format 1 file that holds any of it is a mistake: read as format 1, it would be applied
  // without them.
  f.ang_rmax = 0.0;
  f.common = Common();
  if (a.HasMember("angular_rmax_m")) {
    if (!format2) {
      err = path + ": apply 'angular_rmax_m' needs format lidar_calib/mid360-unit/2";
      return false;
    }
    if (!a["angular_rmax_m"].IsNumber() || !(a["angular_rmax_m"].GetDouble() >= f.rmax)) {
      err = path + ": apply 'angular_rmax_m' must be a number, not below 'rmax_m'";
      return false;
    }
    f.ang_rmax = a["angular_rmax_m"].GetDouble();
  }
  if (fd.HasMember("common")) {
    if (!format2) {
      err = path + ": 'common' needs format lidar_calib/mid360-unit/2";
      return false;
    }
    if (!detail::read_common(fd["common"], f.common, err)) {
      err = path + ": " + err;
      return false;
    }
  }
  return true;
}

}  // namespace mid360
}  // namespace vitom
