/*
 * Copyright 2025 Davide Faconti
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "v6_spin_model.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <tuple>
#include <utility>

namespace Cloudini::detail {
namespace {

// A rotation about z as a unit vector: an angle whose means need no trigonometry.
struct Rotation {
  double c = 1.0;
  double s = 0.0;
};

// The value in the middle, the higher of two. Changes the order of the values, at least one.
double median(std::span<double> values) {
  const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

// The azimuths of a model, in fixed point.
void storeColumns(const std::vector<Rotation>& columns, V6SpinModel& model) {
  model.cos.resize(columns.size());
  model.sin.resize(columns.size());
  for (size_t c = 0; c < columns.size(); ++c) {
    model.cos[c] = static_cast<int32_t>(std::lrint(columns[c].c * 0x1p24));
    model.sin[c] = static_cast<int32_t>(std::lrint(columns[c].s * 0x1p24));
  }
}

// Normalizes a sum of vectors; false when there is no direction in it.
bool normalize(Rotation& a) {
  const double norm = std::hypot(a.c, a.s);
  if (!(norm > 1e-9)) {
    a = {};
    return false;
  }
  a.c /= norm;
  a.s /= norm;
  return true;
}

// The circular means of the columns from their sums. A column without points takes its angle from the nearest
// columns that have some, in equal steps: the model is used for the next clouds too, where it may have points.
bool finishColumns(std::vector<Rotation>& columns) {
  const size_t width = columns.size();
  std::vector<size_t> known;
  for (size_t c = 0; c < width; ++c) {
    if (normalize(columns[c])) {
      known.push_back(c);
    }
  }
  if (known.empty()) {
    return false;
  }
  for (size_t k = 0; k < known.size(); ++k) {
    const size_t first = known[k];
    const size_t gap = k + 1 < known.size() ? known[k + 1] - first : known[0] + width - first;  // wraps around
    if (gap <= 1) {
      continue;
    }
    const Rotation a = columns[first], b = columns[(first + gap) % width];
    const double step = std::atan2(b.s * a.c - b.c * a.s, b.c * a.c + b.s * a.s) / static_cast<double>(gap);
    const double start = std::atan2(a.s, a.c);
    for (size_t j = 1; j < gap; ++j) {
      const double angle = start + step * static_cast<double>(j);
      columns[(first + j) % width] = {std::cos(angle), std::sin(angle)};
    }
  }
  return true;
}

struct Line {
  std::array<double, 3> origin{0.0, 0.0, 0.0};
  std::array<double, 3> direction{1.0, 0.0, 0.0};
  bool fitted = false;  // else this default
};

// One valid point, in quantization steps (not rounded).
struct Point {
  double x, y, z;
  uint32_t column;
  double distance;        // from the field, when there is one
  double azimuth_weight;  // 1 / distance from the z axis, 0 for the points too close to it
};

// Point p in the frame rotated by the azimuth of its column.
std::array<double, 3> unrotate(const Point& p, const Rotation& a) {
  return {p.x * a.c + p.y * a.s, p.y * a.c - p.x * a.s, p.z};
}

// The line through the points of a row: the main axis of their covariance, pointing away from the sensor. Leaves the
// points in `turned`, unrotated.
Line fitLine(
    std::span<const Point> points, const std::vector<Rotation>& columns, std::vector<std::array<double, 3>>& turned) {
  turned.resize(points.size());
  const std::array<double, 3> base = unrotate(points[0], columns[points[0].column]);  // keeps the sums small
  std::array<double, 3> sum{};
  double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    const auto p = turned[i] = unrotate(points[i], columns[points[i].column]);
    const double x = p[0] - base[0], y = p[1] - base[1], z = p[2] - base[2];
    sum[0] += x, sum[1] += y, sum[2] += z;
    xx += x * x, xy += x * y, xz += x * z, yy += y * y, yz += y * z, zz += z * z;
  }
  const double n = static_cast<double>(points.size());
  const std::array<double, 3> mean = {base[0] + sum[0] / n, base[1] + sum[1] / n, base[2] + sum[2] / n};
  xx -= sum[0] * sum[0] / n, xy -= sum[0] * sum[1] / n, xz -= sum[0] * sum[2] / n;
  yy -= sum[1] * sum[1] / n, yz -= sum[1] * sum[2] / n, zz -= sum[2] * sum[2] / n;
  // Power iteration from the direction of the mean: the spread along the beam is far larger than across it,
  // so it converges in a few steps.
  std::array<double, 3> v = mean;
  auto unit = [](std::array<double, 3>& a) {
    const double norm = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (!(norm > 0.0)) {
      return false;
    }
    a = {a[0] / norm, a[1] / norm, a[2] / norm};
    return true;
  };
  if (!unit(v)) {
    v = {1.0, 0.0, 0.0};
  }
  for (int iteration = 0; iteration < 50; ++iteration) {
    std::array<double, 3> w = {
        xx * v[0] + xy * v[1] + xz * v[2], xy * v[0] + yy * v[1] + yz * v[2], xz * v[0] + yz * v[1] + zz * v[2]};
    if (!unit(w)) {
      break;  // all points in one place
    }
    const double change = std::fabs(w[0] - v[0]) + std::fabs(w[1] - v[1]) + std::fabs(w[2] - v[2]);
    v = w;
    if (change < 1e-12) {
      break;
    }
  }
  double along = v[0] * mean[0] + v[1] * mean[1] + v[2] * mean[2];
  if (along < 0.0) {
    v = {-v[0], -v[1], -v[2]};
    along = -along;
  }
  return {{mean[0] - along * v[0], mean[1] - along * v[1], mean[2] - along * v[2]}, v, true};
}

// Whether a direction can be stored with a scale.
bool fits(const Line& line, int scale) {
  const double limit = std::ldexp(static_cast<double>(kSpinMaxDirection), scale - 30);
  return std::all_of(line.direction.begin(), line.direction.end(), [limit](double d) { return std::fabs(d) < limit; });
}

// The line p = O + d * D through the points of a row whose distances d are known, and which are unrotated in `turned`:
// least squares per axis. The default line when the distances are all the same, or D is beyond what the format holds.
Line fitLineToDistances(const Point* points, std::span<const std::array<double, 3>> turned) {
  const size_t count = turned.size();
  double mean_d = 0.0;
  std::array<double, 3> mean{};
  for (size_t i = 0; i < count; ++i) {
    const auto& p = turned[i];
    mean_d += points[i].distance;
    for (size_t axis = 0; axis < 3; ++axis) {
      mean[axis] += p[axis];
    }
  }
  const double n = static_cast<double>(count);
  mean_d /= n;
  for (double& value : mean) {
    value /= n;
  }
  double dd = 0.0;
  std::array<double, 3> dp{};
  for (size_t i = 0; i < count; ++i) {
    const auto& p = turned[i];
    const double d = points[i].distance - mean_d;
    dd += d * d;
    for (size_t axis = 0; axis < 3; ++axis) {
      dp[axis] += d * (p[axis] - mean[axis]);
    }
  }
  if (!(dd > 0.0)) {
    return {};
  }
  Line line;
  line.fitted = true;
  for (size_t axis = 0; axis < 3; ++axis) {
    line.direction[axis] = dp[axis] / dd;
    line.origin[axis] = mean[axis] - mean_d * line.direction[axis];
  }
  return fits(line, kSpinMaxScale) ? line : Line{};
}

// The smallest scale for the directions of the rows `rows`. In meters they all have the same length, the unit of the
// distances: a row with a longer one, whose distances mean something else, does not count.
int chooseScale(
    const std::vector<Line>& lines, const std::vector<size_t>& rows, const std::array<double, 3>& inv_resolution) {
  std::vector<double> lengths;
  for (const size_t r : rows) {
    const auto& d = lines[r].direction;
    lengths.push_back(std::hypot(d[0] / inv_resolution[0], d[1] / inv_resolution[1], d[2] / inv_resolution[2]));
  }
  if (lengths.empty()) {
    return 0;
  }
  std::vector<double> sorted = lengths;
  const double middle = median(sorted);
  int scale = 0;
  for (size_t k = 0; k < rows.size(); ++k) {
    while (lengths[k] < 1.5 * middle && scale < kSpinMaxScale && !fits(lines[rows[k]], scale)) {
      ++scale;
    }
  }
  return scale;
}

constexpr size_t kMinRowPoints = 8;
constexpr int kStepRounds = 5;
constexpr int kTrims = 5;          // of the points far from a model with a motion
// A model in another frame leaves out the one in the frame of the cloud when the median distance of the points to it is
// below this share of the one to the latter.
constexpr double kOtherFrameOnly = 0.5;
constexpr size_t kRefitRows = 32;  // whose points give the azimuths of the next clouds

// Of the azimuths, in (1, 2). Error left on the Ouster scans: lowest with 1.7 to 1.85.
constexpr double kOverRelaxation = 1.7;

// Whether a sample of the cloud has a point farther than 1 m from the z axis. A depth camera looks along z: it
// has none, and a spinning lidar always does.
bool reachesAroundAxis(const V6SpinInput& input) {
  const size_t count = input.width * input.height;
  const size_t stride = (count / 2048) | 1;  // odd: not the same columns in every row
  for (size_t i = 0; i < count; i += stride) {
    float x, y;
    std::memcpy(&x, input.points + i * input.point_step + input.offset[0], sizeof(x));
    std::memcpy(&y, input.points + i * input.point_step + input.offset[1], sizeof(y));
    if (x * x + y * y > 1.0f && std::isfinite(x) && std::isfinite(y)) {
      return true;
    }
  }
  return false;
}

// Fast Fourier transform, in place, of 2^k values.
void fourier(std::vector<std::complex<double>>& a) {
  const size_t n = a.size();
  for (size_t i = 1, j = 0; i < n; ++i) {
    size_t bit = n / 2;
    for (; j & bit; bit /= 2) {
      j ^= bit;
    }
    j ^= bit;
    if (i < j) {
      std::swap(a[i], a[j]);
    }
  }
  for (size_t half = 1; half < n; half *= 2) {
    const std::complex<double> turn = std::polar(1.0, -std::numbers::pi / static_cast<double>(half));
    std::complex<double> w = 1.0;
    for (size_t k = 0; k < half; ++k, w *= turn) {
      for (size_t i = k; i < n; i += 2 * half) {
        const std::complex<double> odd = w * a[i + half];
        a[i + half] = a[i] - odd;
        a[i] += odd;
      }
    }
  }
}

// The number of range steps per mm of a sensor that measures multiples of a step (of 1/3 to 50 mm), from the ranges
// in mm of points in the order of some rows; `row_start` has the first point of each row and the end. 0 when there is
// no step. Uses differences between the points of a row, in which the unknown offset of the row cancels out.
double findRangeSteps(const std::vector<double>& range, const std::vector<size_t>& row_start) {
  // 1. the spectrum of the differences between neighbors
  constexpr size_t kBins = 8192;
  constexpr double kBinsPerMm = 10.0;
  std::vector<std::complex<double>> spectrum(kBins);
  size_t count = 0;
  for (size_t r = 0; r + 1 < row_start.size(); ++r) {
    for (size_t i = row_start[r] + 1; i < row_start[r + 1]; ++i) {
      const double bin = std::fabs(range[i] - range[i - 1]) * kBinsPerMm;
      // equal ranges say nothing about the step, and there may be many
      if (bin > 2.5 && bin < static_cast<double>(kBins / 2)) {
        spectrum[static_cast<size_t>(bin)] += 1.0;
        ++count;
      }
    }
  }
  if (count < 256) {
    return 0.0;
  }
  fourier(spectrum);
  const double bins_per_step = static_cast<double>(kBins) / kBinsPerMm;
  const auto strength = [&](size_t k) { return std::abs(spectrum[k]) / static_cast<double>(count); };
  auto k = static_cast<size_t>(bins_per_step / 50.0);
  const auto last = static_cast<size_t>(bins_per_step * 3.0);
  while (k < last && strength(k) > 0.25) {
    ++k;  // most differences are small: strong at low frequencies
  }
  double peak = 0.0;
  for (size_t j = k; j <= last; ++j) {
    peak = std::max(peak, strength(j));
  }
  if (peak < 0.2) {
    return 0.0;
  }
  while (strength(k) < 0.5 * peak) {
    ++k;
  }
  while (k < last && strength(k + 1) > strength(k)) {
    ++k;  // the first peak: the others are its multiples
  }
  double steps = static_cast<double>(k) / bins_per_step;

  // 2. more digits, from points farther and farther apart
  double error = 1.0 / bins_per_step;
  for (double reach = 800.0; reach < 60000.0; reach *= 3.0) {
    std::vector<double> differences;
    const size_t wanted = 2048;
    const size_t stride = range.size() / (4 * wanted) + 1;
    for (size_t r = 0; r + 1 < row_start.size(); ++r) {
      const size_t size = row_start[r + 1] - row_start[r];
      for (size_t i = 0; i < size; i += stride) {
        const double d = range[row_start[r] + i] - range[row_start[r] + (i * 7 + size / 3) % size];
        if (std::fabs(d) < reach && std::fabs(d) > 0.2 * reach) {
          differences.push_back(d);
        }
      }
    }
    if (differences.size() < 256) {
      continue;
    }
    constexpr int kTries = 12;  // on each side
    std::array<double, 2 * kTries + 1> sums{};
    for (const double d : differences) {
      // the sum of cos(2 pi * candidate * d) for candidates in equal steps: a turn from one to the next
      const double first = 2.0 * std::numbers::pi * (steps - error) * d,
                   turn = 2.0 * std::numbers::pi * error / kTries * d;
      double c = std::cos(first), s = std::sin(first);
      const double turn_c = std::cos(turn), turn_s = std::sin(turn);
      for (double& sum : sums) {
        sum += c;
        const double next = c * turn_c - s * turn_s;
        s = s * turn_c + c * turn_s;
        c = next;
      }
    }
    double best = -1.0, best_steps = steps;
    for (int j = -kTries; j <= kTries; ++j) {
      const double sum = sums[static_cast<size_t>(j + kTries)];
      if (sum > best) {
        best = sum;
        best_steps = steps + error * j / kTries;
      }
    }
    steps = best_steps;
    error = std::min(error, 0.3 / reach);
  }
  return steps;
}

// The frame of a model (see V6SpinMotion) in quantization steps and radians: T.x, T.y, V, w0, w1. T.z is apart: the
// lines may have it as well, so there is nothing to solve.
struct Frame {
  static constexpr size_t kSize = 9;
  static constexpr size_t kCentre = 2;  // the size without a motion
  std::array<double, kSize> value{};
  double centre_z = 0.0;
  int axis = 0;

  // The point that the frame takes to p at time t.
  std::array<double, 3> back(double px, double py, double pz, double t) const {
    const auto& v = value;
    const double x = px - v[0] - t * v[2], y = py - v[1] - t * v[3], z = pz - centre_z - t * v[4];
    const double a = v[5] + t * v[7], b = v[6] + t * v[8];
    const double z1 = z - a * y + b * x;
    const double x1 = x - b * z1, y1 = y + a * z1;
    return {x1, y1, z - a * y1 + b * x1};
  }
};

double timeOf(size_t column, size_t width) {
  return static_cast<double>(v6SpinTime(column, width)) * 0x1p-20;
}

// Solves the n equations a * x = b, with a symmetric and positive definite; x takes the place of b. False if it is not.
bool solveCholesky(std::vector<double>& a, std::vector<double>& b) {
  const size_t n = b.size();
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = 0; j <= i; ++j) {
      double sum = a[i * n + j];
      for (size_t k = 0; k < j; ++k) {
        sum -= a[i * n + k] * a[j * n + k];
      }
      if (i == j && !(sum > 0.0)) {
        return false;
      }
      a[i * n + j] = i == j ? std::sqrt(sum) : sum / a[j * n + j];
    }
    double sum = b[i];
    for (size_t k = 0; k < i; ++k) {
      sum -= a[i * n + k] * b[k];
    }
    b[i] = sum / a[i * n + i];
  }
  for (size_t i = n; i-- > 0;) {
    for (size_t k = i + 1; k < n; ++k) {
      b[i] -= a[k * n + i] * b[k];
    }
    b[i] /= a[i * n + i];
  }
  return true;
}

constexpr int kMotionRounds = 6;
constexpr size_t kMotionRows = 16;  // whose points give the frame: more do not make it better
constexpr size_t kMotionColumns = 256;

// The centre, and the motion when `size` is Frame::kSize, that bring some points of a cloud nearest to the lines of
// their rows, by Gauss-Newton steps from the ones given, together with the azimuths of their columns and, when
// `free_rows`, with the lines. `row` has that of each point. These change with the motion too much to be fitted in
// turns. The points that stay far from the model count little. Returns the median distance to the lines, in
// quantization steps; infinity when there is no solution.
double solveFrame(
    const std::vector<Point>& points, const std::vector<uint32_t>& row, std::vector<Rotation> columns,
    std::vector<Line> lines, bool free_rows, size_t frame_size, Frame& frame,
    std::vector<double>* distances = nullptr) {
  constexpr double kNone = std::numeric_limits<double>::infinity();
  // The unknowns: 4 per row, the offset of the origin and of the direction in two directions across the line, and the
  // motion. That of each column is eliminated.
  std::vector<size_t> row_index(lines.size(), 0), column_index(columns.size(), 0);
  std::vector<size_t> used_rows, used_columns;
  const auto index = [](std::vector<size_t>& table, std::vector<size_t>& used, size_t key) {
    if (table[key] == 0) {
      used.push_back(key);
      table[key] = used.size();
    }
    return table[key] - 1;
  };
  for (size_t i = 0; i < points.size(); ++i) {
    index(row_index, used_rows, row[i]);
    index(column_index, used_columns, points[i].column);
  }
  const size_t first_motion = free_rows ? 4 * used_rows.size() : 0;
  const size_t size = first_motion + frame_size;
  if (points.size() < 2 * (size + used_columns.size())) {
    return kNone;
  }
  struct Residual {
    double along;
    std::array<double, 2> value;  // in the two directions across the line
  };
  std::vector<Residual> residuals(points.size());
  std::vector<double> times;  // of the used columns
  for (const size_t c : used_columns) {
    times.push_back(timeOf(c, columns.size()));
  }
  std::vector<std::array<std::array<double, 3>, 2>> across(used_rows.size());  // two directions across each line
  std::vector<double> sorted(points.size());
  double before = kNone;  // the median distance to the model, of the last round
  Frame solved = frame;
  for (int round = 0; round <= kMotionRounds; ++round) {
    for (size_t r = 0; r < used_rows.size(); ++r) {
      const auto& d = lines[used_rows[r]].direction;
      const double level = std::hypot(d[0], d[1]);
      if (!(level > 1e-3)) {
        return kNone;  // a line along z
      }
      across[r][0] = {-d[1] / level, d[0] / level, 0.0};
      across[r][1] = {-d[2] * d[0] / level, -d[2] * d[1] / level, level};
    }
    for (size_t i = 0; i < points.size(); ++i) {
      const Point& p = points[i];
      const Line& line = lines[row[i]];
      const auto& d = line.direction;
      const auto& e = across[row_index[row[i]] - 1];
      const auto m = solved.back(p.x, p.y, p.z, times[column_index[p.column] - 1]);
      auto q = unrotate({m[0], m[1], m[2], p.column, 0.0, 0.0}, columns[p.column]);
      Residual& r = residuals[i];
      r.along = 0.0;
      for (size_t axis = 0; axis < 3; ++axis) {
        q[axis] -= line.origin[axis];
        r.along += q[axis] * d[axis];
      }
      for (size_t k = 0; k < 2; ++k) {
        r.value[k] = q[0] * e[k][0] + q[1] * e[k][1] + q[2] * e[k][2];
      }
      sorted[i] = std::hypot(r.value[0], r.value[1]);
    }
    std::vector<double> in_order;
    if (distances) {
      in_order = sorted;
    }
    const double middle = median(sorted);
    const bool better = middle < before, much_better = middle < 0.98 * before;
    if (better) {
      before = middle;
      frame = solved;
      if (distances) {
        *distances = std::move(in_order);
      }
    }
    if (!much_better || round == kMotionRounds) {
      break;  // as near as it gets
    }
    const double spread = std::max(2.5 * middle, 0.05);

    std::vector<double> normal(size * size, 0.0), right(size, 0.0);  // the lower triangle
    std::vector<double> of_column(used_columns.size() * size, 0.0);
    std::vector<double> column_normal(used_columns.size(), 0.0), column_right(used_columns.size(), 0.0);
    for (size_t i = 0; i < points.size(); ++i) {
      const Residual& r = residuals[i];
      const Line& line = lines[row[i]];
      const Rotation& a = columns[points[i].column];
      const double off = (r.value[0] * r.value[0] + r.value[1] * r.value[1]) / (spread * spread);
      const double weight = 1.0 / (1.0 + off);
      const size_t c = column_index[points[i].column] - 1;
      const double t = times[c];
      std::array<double, 3> m;  // on the line, then rotated
      for (size_t axis = 0; axis < 3; ++axis) {
        m[axis] = line.origin[axis] + r.along * line.direction[axis];
      }
      const std::array<double, 3> w = {m[0] * a.c - m[1] * a.s, m[0] * a.s + m[1] * a.c, m[2]};
      for (size_t k = 0; k < 2; ++k) {
        const auto& e = across[row_index[row[i]] - 1][k];
        const std::array<double, 3> n = {e[0] * a.c - e[1] * a.s, e[0] * a.s + e[1] * a.c, e[2]};
        // the derivatives of the residual for the unknowns that change it
        const double of_a = w[1] * n[2] - w[2] * n[1], of_b = w[2] * n[0] - w[0] * n[2];
        const std::array<double, 2 + Frame::kSize> jacobian = {1.0,      r.along, n[0], n[1],     t * n[0], t * n[1],
                                                               t * n[2], of_a,    of_b, t * of_a, t * of_b};
        std::array<size_t, 2 + Frame::kSize> unknown;
        const size_t skip = free_rows ? 0 : 2;
        for (size_t j = 0; j < jacobian.size(); ++j) {
          unknown[j] = j < 2 ? 4 * (row_index[row[i]] - 1) + 2 * k + j : first_motion + j - 2;
        }
        const double of_azimuth = m[0] * e[1] - m[1] * e[0];
        column_normal[c] += weight * of_azimuth * of_azimuth;
        column_right[c] += weight * of_azimuth * r.value[k];
        for (size_t j = skip; j < 2 + frame_size; ++j) {
          const double weighted = weight * jacobian[j];
          right[unknown[j]] += weighted * r.value[k];
          of_column[c * size + unknown[j]] += weighted * of_azimuth;
          for (size_t l = skip; l <= j; ++l) {
            normal[unknown[j] * size + unknown[l]] += weighted * jacobian[l];
          }
        }
      }
    }
    std::vector<double> scale(size);
    for (size_t j = 0; j < size; ++j) {
      scale[j] = 1.0 / std::sqrt(normal[j * size + j] + 1e-12);
    }
    for (size_t c = 0; c < used_columns.size(); ++c) {
      const double* const g = &of_column[c * size];
      if (!(column_normal[c] > 0.0)) {
        continue;
      }
      for (size_t j = 0; j < size; ++j) {
        const double factor = g[j] / column_normal[c];
        right[j] -= factor * column_right[c];
        for (size_t l = 0; factor != 0.0 && l <= j; ++l) {
          normal[j * size + l] -= factor * g[l];
        }
      }
    }
    for (size_t j = 0; j < size; ++j) {
      right[j] *= scale[j];
      for (size_t l = 0; l <= j; ++l) {
        normal[j * size + l] *= scale[j] * scale[l];
      }
      normal[j * size + j] += 1e-7;  // all rows and columns may turn together
    }
    if (!solveCholesky(normal, right)) {
      return kNone;
    }
    for (size_t j = 0; j < size; ++j) {
      right[j] *= scale[j];
    }
    for (size_t j = 0; j < frame_size; ++j) {
      solved.value[j] += right[first_motion + j];
      if (!std::isfinite(solved.value[j])) {
        return kNone;
      }
    }
    for (size_t c = 0; c < used_columns.size(); ++c) {
      double angle = column_right[c];
      for (size_t j = 0; j < size; ++j) {
        angle -= of_column[c * size + j] * right[j];
      }
      angle = column_normal[c] > 0.0 ? angle / column_normal[c] : 0.0;
      Rotation& a = columns[used_columns[c]];
      a = {a.c * std::cos(angle) - a.s * std::sin(angle), a.s * std::cos(angle) + a.c * std::sin(angle)};
    }
    for (size_t r = 0; free_rows && r < used_rows.size(); ++r) {
      Line& line = lines[used_rows[r]];
      const auto& [e0, e1] = across[r];
      double norm = 0.0;
      for (size_t axis = 0; axis < 3; ++axis) {
        line.origin[axis] += right[4 * r] * e0[axis] + right[4 * r + 2] * e1[axis];
        line.direction[axis] += right[4 * r + 1] * e0[axis] + right[4 * r + 3] * e1[axis];
        norm += line.direction[axis] * line.direction[axis];
      }
      for (double& value : line.direction) {
        value /= std::sqrt(norm);
      }
    }
  }
  return before;
}

// The largest precision, up to `fraction`, that leaves room for a centre.
int centreFraction(const Frame& frame, int fraction) {
  const double largest =
      0x1p12 * std::max({std::fabs(frame.value[0]), std::fabs(frame.value[1]), std::fabs(frame.centre_z)});
  while (fraction > kSpinMinFraction && largest >= static_cast<double>(v6SpinMaxShift(fraction))) {
    --fraction;
  }
  return fraction;
}

// Stores a frame in a model; false when it is beyond the limits of the format.
bool setFrame(const Frame& frame, V6SpinModel& model) {
  bool ok = true;
  const auto fixed = [&ok](double value, double unit, int64_t limit) {
    ok &= std::fabs(value * unit) < static_cast<double>(limit);  // false for NaN
    return ok ? std::llrint(value * unit) : 0;
  };
  const int64_t max_shift = v6SpinMaxShift(model.fraction);
  model.axis = frame.axis;
  model.centre = {
      fixed(frame.value[0], 0x1p12, max_shift), fixed(frame.value[1], 0x1p12, max_shift),
      fixed(frame.centre_z, 0x1p12, max_shift)};
  for (size_t k = 0; k < model.motion.speed.size(); ++k) {
    model.motion.speed[k] = fixed(frame.value[Frame::kCentre + k], 0x1p12, max_shift);
  }
  for (size_t k = 0; k < model.motion.tilt.size(); ++k) {
    model.motion.tilt[k] = fixed(frame.value[Frame::kCentre + model.motion.speed.size() + k], 0x1p30, kSpinMaxTilt);
  }
  model.has_motion |= !model.motion.empty();  // a model that moves stays one: the vehicle may just stand still
  return ok;
}

// A frame to start from, for a sensor whose columns are equal steps of a turn: the axis, the centre and the direction
// (+1 or -1) of the turn that fit best to some points of a cloud, row by row. In the plane across the axis, a point u
// turned back by the azimuth of its column lies on a line in the direction n of its row, through the centre turned
// back:
//
//     Im((u - T) exp(-i A) conj(n)) = 0
//
// which is linear in n and in two products k of T and n.
bool findFrame(
    const std::vector<Point>& points, const std::vector<uint32_t>& row, size_t width, size_t height, Frame& frame,
    double& direction) {
  std::vector<Rotation> steps(width);  // of the turn in the direction +1
  for (size_t c = 0; c < width; ++c) {
    const double angle = 2.0 * std::numbers::pi * static_cast<double>(c) / static_cast<double>(width);
    steps[c] = {std::cos(angle), std::sin(angle)};
  }
  double best = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis) {
    for (const double sign : {1.0, -1.0}) {
      struct Sums {
        double n = 0.0, vv[3] = {}, vk[4] = {}, kk[3] = {}, uu = 0.0;
      };
      std::vector<Sums> sums(height);
      for (size_t i = 0; i < points.size(); ++i) {
        const Point& p = points[i];
        const std::array<double, 3> v = {p.x, p.y, p.z};
        const double x = v[v6SpinCoordinate(axis, 0)], y = v[v6SpinCoordinate(axis, 1)];
        const double c = steps[p.column].c, s = sign * steps[p.column].s;
        // the residual is a . n - b . k
        const double a0 = y * c - x * s, a1 = -(x * c + y * s);
        Sums& sum = sums[row[i]];
        sum.n += 1.0, sum.uu += x * x + y * y;
        sum.vv[0] += a0 * a0, sum.vv[1] += a0 * a1, sum.vv[2] += a1 * a1;
        sum.vk[0] += a0 * c, sum.vk[1] += a0 * s, sum.vk[2] += a1 * c, sum.vk[3] += a1 * s;
        sum.kk[0] += c * c, sum.kk[1] += c * s, sum.kk[2] += s * s;
      }
      std::vector<double> x, y, errors;
      for (const Sums& sum : sums) {
        const double det = sum.kk[0] * sum.kk[2] - sum.kk[1] * sum.kk[1];
        if (sum.n < static_cast<double>(kMinRowPoints) || !(det > 1e-6 * sum.n * sum.n)) {
          continue;
        }
        // k = K^-1 V^T n, and n the unit vector with the smallest error
        const double k00 = (sum.kk[2] * sum.vk[0] - sum.kk[1] * sum.vk[1]) / det;
        const double k01 = (sum.kk[2] * sum.vk[2] - sum.kk[1] * sum.vk[3]) / det;
        const double k10 = (sum.kk[0] * sum.vk[1] - sum.kk[1] * sum.vk[0]) / det;
        const double k11 = (sum.kk[0] * sum.vk[3] - sum.kk[1] * sum.vk[2]) / det;
        const double e00 = sum.vv[0] - sum.vk[0] * k00 - sum.vk[1] * k10;
        const double e01 = sum.vv[1] - sum.vk[0] * k01 - sum.vk[1] * k11;
        const double e11 = sum.vv[2] - sum.vk[2] * k01 - sum.vk[3] * k11;
        const double turn = 0.5 * std::atan2(2.0 * e01, e00 - e11) + 0.5 * std::numbers::pi;
        const double n0 = std::cos(turn), n1 = std::sin(turn);
        const double error = e00 * n0 * n0 + 2.0 * e01 * n0 * n1 + e11 * n1 * n1;
        const double k0 = k00 * n0 + k01 * n1, k1 = k10 * n0 + k11 * n1;
        x.push_back(-(k0 * n1 + k1 * n0));
        y.push_back(k0 * n0 - k1 * n1);
        errors.push_back(std::max(error, 0.0) / std::max(sum.uu, 1e-9));
      }
      if (errors.empty()) {
        continue;
      }
      const double error = median(errors);
      if (error < best) {
        best = error;
        direction = sign;
        frame = {};
        frame.axis = axis;
        frame.value[0] = median(x);
        frame.value[1] = median(y);
      }
    }
  }
  return std::isfinite(best);
}

// The height along the axis where the lines pass nearest to it: the median.
double centreHeight(const std::vector<Line>& lines) {
  std::vector<double> heights;
  for (const Line& line : lines) {
    const auto &o = line.origin, &d = line.direction;
    const double dd = d[0] * d[0] + d[1] * d[1];
    if (line.fitted && dd > 1e-6) {
      heights.push_back(o[2] - (o[0] * d[0] + o[1] * d[1]) / dd * d[2]);
    }
  }
  if (heights.empty()) {
    return 0.0;
  }
  return median(heights);
}

// The frame in which some points of a cloud, with the coordinates of the cloud, are nearest to a model. `columns` and
// `lines` are those of the model in the frame of the cloud, when it has one. A centre that explains the points is
// enough; else there is also a motion, from the start that ends nearest to the points. Returns their median distance to
// that model, in quantization steps; infinity when there is none. `distances` has that of every point, NaN
// for those that the model was not fitted to.
double fitFrame(
    const std::vector<Point>& points, const std::vector<uint32_t>& row, const std::vector<Rotation>& columns,
    const std::vector<Line>& lines, bool has_model, const V6SpinInput& input, Frame& frame,
    std::vector<double>& distances) {
  double best = std::numeric_limits<double>::infinity();
  std::vector<double> of_points;
  Frame found;
  double direction = 1.0;
  const auto& inv = input.inv_resolution;
  if (inv[0] == inv[1] && inv[0] == inv[2] && findFrame(points, row, input.width, input.height, found, direction)) {
    std::vector<Point> turned = points;
    std::vector<Rotation> steps(input.width);
    for (size_t c = 0; c < input.width; ++c) {
      const double angle =
          direction * 2.0 * std::numbers::pi * static_cast<double>(c) / static_cast<double>(input.width);
      steps[c] = {std::cos(angle), std::sin(angle)};
    }
    std::vector<Line> turned_lines(input.height);
    std::vector<Point> centred;
    std::vector<std::array<double, 3>> unused;
    for (size_t i = 0, first = 0; i < turned.size(); ++i) {
      const Point& p = points[i];
      const std::array<double, 3> v = {p.x, p.y, p.z};
      const auto at = [&](size_t k) { return v[v6SpinCoordinate(found.axis, k)]; };
      turned[i] = {at(0), at(1), at(2), p.column, 0.0, 0.0};
      centred.push_back({at(0) - found.value[0], at(1) - found.value[1], at(2), p.column, 0.0, 0.0});
      if (i + 1 == turned.size() || row[i + 1] != row[i]) {
        if (i + 1 - first >= kMinRowPoints) {
          turned_lines[row[i]] = fitLine(std::span(centred).subspan(first), steps, unused);
        }
        first = i + 1;
      }
    }
    found.centre_z = centreHeight(turned_lines);
    for (Line& line : turned_lines) {
      line.origin[2] -= found.centre_z;
    }
    best = solveFrame(turned, row, steps, turned_lines, /*free_rows=*/true, Frame::kCentre, found, &distances);
    frame = found;
    if (best <= 1.0) {
      return best;
    }
    if (std::isfinite(best)) {
      const double moving =
          solveFrame(turned, row, steps, turned_lines, /*free_rows=*/true, Frame::kSize, found, &of_points);
      if (moving < best) {
        best = moving;
        frame = found;
        distances = of_points;
      }
      if (best <= 1.0) {
        return best;
      }
    }
  }
  if (has_model) {
    std::vector<Point> far;
    std::vector<uint32_t> far_row;
    std::vector<size_t> far_index;
    for (size_t i = 0; i < points.size(); ++i) {
      if (points[i].azimuth_weight > 0.0 && lines[row[i]].fitted) {
        far.push_back(points[i]);
        far_row.push_back(row[i]);
        far_index.push_back(i);
      }
    }
    Frame moving;
    const double distance =
        solveFrame(far, far_row, columns, lines, /*free_rows=*/true, Frame::kSize, moving, &of_points);
    if (distance < best) {
      best = distance;
      frame = moving;
      distances.assign(points.size(), std::numeric_limits<double>::quiet_NaN());
      for (size_t k = 0; k < far.size(); ++k) {
        distances[far_index[k]] = of_points[k];
      }
    }
  }
  return best;
}

}  // namespace

namespace {

// The motion at the time of a column: the rotation, scaled by 2^30, and the centre, scaled by 2^12.
struct MotionAt {
  int64_t a, b;
  std::array<int64_t, 3> centre;

  MotionAt(const V6SpinModel& model, size_t column, size_t width) {
    const int64_t t = v6SpinTime(column, width);
    const auto& speed = model.motion.speed;
    const auto& tilt = model.motion.tilt;
    a = tilt[0] + ((t * tilt[2]) >> 20), b = tilt[1] + ((t * tilt[3]) >> 20);
    for (size_t axis = 0; axis < 3; ++axis) {
      centre[axis] = model.centre[axis] + ((t * speed[axis]) >> 20);
    }
  }
};

}  // namespace

void setV6SpinCosSin(V6SpinModel& model) {
  model.cos_sin.resize(model.cos.size());
  for (size_t c = 0; c < model.cos_sin.size(); ++c) {
    model.cos_sin[c] = {model.cos[c], model.sin[c]};
  }
}

void setV6SpinMotion(V6SpinModel& model) {
  const size_t width = model.has_motion ? model.cos.size() : 0;
  model.motion_columns.resize(width);
  for (size_t column = 0; column < width; ++column) {
    const MotionAt motion(model, column, width);
    const int64_t a = motion.a, b = motion.b, c = model.cos[column], s = model.sin[column];
    V6SpinMotionColumn& m = model.motion_columns[column];
    // (a, b, 0) x (x, y, z) = (b z, -a z, a y - b x), with x and y before the rotation Rz in the last one
    m.x_of_z = static_cast<int32_t>(b >> 6);
    m.y_of_z = static_cast<int32_t>(-(a >> 6));
    m.z_of_x = static_cast<int32_t>((a * s - b * c) >> 30);
    m.z_of_y = static_cast<int32_t>((a * c + b * s) >> 30);
    for (size_t axis = 0; axis < 3; ++axis) {
      m.shift[axis] = v6SpinShiftXY(motion.centre[axis], model.fraction);
    }
  }
}

void setV6SpinMotionBack(V6SpinModel& model) {
  const size_t width = model.has_motion ? model.cos.size() : 0;
  model.motion_back.resize(width);
  for (size_t column = 0; column < width; ++column) {
    const MotionAt motion(model, column, width);
    V6SpinMotionBack& back = model.motion_back[column];
    for (size_t axis = 0; axis < 3; ++axis) {
      back.shift[axis] = static_cast<float>(motion.centre[axis]) * 0x1p-12f;
    }
    back.a = static_cast<float>(motion.a) * 0x1p-30f;
    back.b = static_cast<float>(motion.b) * 0x1p-30f;
  }
}

bool FitV6SpinModel(
    const V6SpinInput& input, V6SpinModel& model, V6SpinModel* in_steps, V6SpinModel* other_frame,
    V6SpinModel* other_in_steps) {
  model = {};
  for (V6SpinModel* other : {other_frame, other_in_steps}) {
    if (other) {
      *other = {};
    }
  }
  if (in_steps) {
    *in_steps = {};
  }
  if (!reachesAroundAxis(input)) {
    return false;
  }
  const size_t width = input.width, height = input.height;

  // the valid points, row by row
  std::vector<Point> points;
  points.reserve(width * height);
  std::vector<size_t> row_start(height + 1, 0);
  for (size_t r = 0; r < height; ++r) {
    for (size_t c = 0; c < width; ++c) {
      const uint8_t* ptr = input.points + (r * width + c) * input.point_step;
      std::array<double, 3> v;
      bool usable = true, zero = true;
      for (size_t axis = 0; axis < 3; ++axis) {
        float value;
        std::memcpy(&value, ptr + input.offset[axis], sizeof(value));
        v[axis] = static_cast<double>(value) * input.inv_resolution[axis];
        usable &= std::fabs(v[axis]) < kSpinMaxQuantized;  // false for NaN
        zero &= value == 0.0f;
      }
      if (usable && !zero) {
        const double distance = std::hypot(v[0], v[1]);
        const bool far = distance > input.inv_resolution[0];  // 1 m
        const double d = input.distance.empty() ? 0.0 : static_cast<double>(input.distance[r * width + c]);
        points.push_back({v[0], v[1], v[2], static_cast<uint32_t>(c), d, far ? 1.0 / distance : 0.0});
      }
    }
    row_start[r + 1] = points.size();
  }

  // 1. the azimuths of the columns and an offset per row
  std::vector<Rotation> columns(width);
  const auto fit_azimuths = [&] {
    std::vector<Rotation> offsets(height);
    for (int round = 0; round < 3; ++round) {
      std::vector<Rotation> sums(width, {0.0, 0.0});
      for (size_t r = 0; r < height; ++r) {
        const Rotation o = offsets[r];
        for (size_t i = row_start[r]; i < row_start[r + 1]; ++i) {
          const Point& p = points[i];
          sums[p.column].c += p.azimuth_weight * (p.x * o.c + p.y * o.s);
          sums[p.column].s += p.azimuth_weight * (p.y * o.c - p.x * o.s);
        }
      }
      if (!finishColumns(sums)) {
        return false;
      }
      columns = std::move(sums);
      for (size_t r = 0; r < height; ++r) {
        Rotation sum{0.0, 0.0};
        for (size_t i = row_start[r]; i < row_start[r + 1]; ++i) {
          const Point& p = points[i];
          const Rotation a = columns[p.column];
          sum.c += p.azimuth_weight * (p.x * a.c + p.y * a.s);
          sum.s += p.azimuth_weight * (p.y * a.c - p.x * a.s);
        }
        normalize(sum);
        offsets[r] = sum;
      }
    }
    return true;
  };

  // 2. a line per row, then the azimuths again as the angles from the model to the points
  std::vector<Line> lines(height);
  std::vector<std::array<double, 3>> turned;  // the points of a row, unrotated
  const auto unrotate_row = [&](size_t r) {
    turned.resize(row_start[r + 1] - row_start[r]);
    for (size_t k = 0; k < turned.size(); ++k) {
      const Point& p = points[row_start[r] + k];
      turned[k] = unrotate(p, columns[p.column]);
    }
  };
  // `known`: with the distances of the points, that set_distances(r) can change before each round, from `turned`.
  const auto fit_rounds = [&](int rounds, bool known, auto&& set_distances) {
    for (int round = 0; round < rounds; ++round) {
      std::vector<Rotation> sums(width, {0.0, 0.0});
      for (size_t r = 0; r < height; ++r) {
        const size_t count = row_start[r + 1] - row_start[r];
        if (count < kMinRowPoints) {
          continue;  // no line: it says nothing about the azimuths
        }
        const std::span<const Point> row = std::span(points).subspan(row_start[r], count);
        if (known) {
          unrotate_row(r);
          set_distances(r);
          lines[r] = fitLineToDistances(row.data(), turned);
        } else {
          lines[r] = fitLine(row, columns, turned);
        }
        const Line line = lines[r];
        for (size_t i = row_start[r]; i < row_start[r + 1]; ++i) {
          const Point& p = points[i];
          double d = p.distance;
          if (!known) {
            const auto& q = turned[i - row_start[r]];
            d = std::nearbyint(
                (q[0] - line.origin[0]) * line.direction[0] + (q[1] - line.origin[1]) * line.direction[1] +
                (q[2] - line.origin[2]) * line.direction[2]);
          }
          const double mx = line.origin[0] + d * line.direction[0], my = line.origin[1] + d * line.direction[1];
          // the angle of the point minus the angle of the model, weighted with the distance of the model
          sums[p.column].c += p.azimuth_weight * (p.x * mx + p.y * my);
          sums[p.column].s += p.azimuth_weight * (p.y * mx - p.x * my);
        }
      }
      if (!finishColumns(sums)) {
        return false;
      }
      if (round > 0 && round + 1 < rounds) {
        // Lines and azimuths follow each other slowly when the rows have few points: go farther than the correction,
        // but not in the last round, which removes the noise that this leaves.
        for (size_t c = 0; c < width; ++c) {
          const Rotation a = columns[c];
          const double angle =
              kOverRelaxation * std::atan2(sums[c].s * a.c - sums[c].c * a.s, sums[c].c * a.c + sums[c].s * a.s);
          sums[c] = {a.c * std::cos(angle) - a.s * std::sin(angle), a.s * std::cos(angle) + a.c * std::sin(angle)};
        }
      }
      columns = std::move(sums);
    }
    return true;
  };
  bool fitted = fit_azimuths() && fit_rounds(6, !input.distance.empty(), [](size_t) {});

  Frame frame;  // of the points: another one than that of the cloud after step 5
  // 3. fixed point, with room for distances twice as far in the next clouds
  const auto to_fixed_point = [&](bool known, V6SpinModel& model) {
    double farthest = 0.0;
    for (const Point& p : points) {
      farthest = std::max(farthest, known ? std::fabs(p.distance) : std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z));
    }
    std::vector<size_t> fitted;
    for (size_t r = 0; r < height; ++r) {
      if (row_start[r + 1] - row_start[r] >= kMinRowPoints) {
        fitted.push_back(r);
      }
    }
    const int scale = chooseScale(lines, fitted, input.inv_resolution);
    for (Line& line : lines) {
      line = fits(line, scale) ? line : Line{};
    }
    int fraction = centreFraction(frame, kSpinMaxFraction);
    while (fraction > kSpinMinFraction && 2.0 * farthest >= static_cast<double>(v6SpinMaxDistance(fraction, scale))) {
      --fraction;
    }
    model.fraction = fraction;
    model.scale = scale;
    storeColumns(columns, model);
    model.rows.resize(height);
    for (size_t r = 0; r < height; ++r) {
      model.rows[r].fitted = lines[r].fitted;
      for (size_t axis = 0; axis < 3; ++axis) {
        const double origin = lines[r].origin[axis] * 0x1p12;
        if (!(std::fabs(origin) < static_cast<double>(v6SpinMaxOrigin(fraction)))) {
          model = {};
          return false;
        }
        model.rows[r].origin[axis] = std::llrint(origin);
        model.rows[r].direction[axis] = std::llrint(std::ldexp(lines[r].direction[axis], 30 - scale));
      }
    }
    if (!setFrame(frame, model)) {
      model = {};
      return false;
    }
    setV6SpinCosSin(model);
    setV6SpinMotion(model);
    setV6SpinMotionBack(model);
    return true;
  };
  fitted = fitted && to_fixed_point(!input.distance.empty(), model);
  // How far a point is from the line of its row, in the plane across it.
  const auto distance_to_line = [&](const Point& p, const Line& line) {
    const auto q = unrotate(p, columns[p.column]);
    std::array<double, 3> v;
    double along = 0.0, square = 0.0;
    for (size_t axis = 0; axis < 3; ++axis) {
      v[axis] = q[axis] - line.origin[axis];
      along += v[axis] * line.direction[axis];
      square += v[axis] * v[axis];
    }
    return std::sqrt(std::max(0.0, square - along * along));
  };
  // Some points for the search of another frame, when most are off this model.
  std::vector<Point> sample;
  std::vector<uint32_t> sample_row;
  std::vector<size_t> far_sample;     // of the sample, those that say how good this model is,
  std::vector<double> far_distances;  // and how far they are from its lines
  if (other_frame && input.distance.empty()) {
    size_t off = 0;
    const size_t rows_step = (height + kMotionRows - 1) / kMotionRows;
    const size_t columns_step = (width + kMotionColumns - 1) / kMotionColumns;
    for (size_t r = 0; r < height; r += rows_step) {
      for (size_t i = row_start[r]; i < row_start[r + 1]; ++i) {
        if (points[i].column % columns_step == 0) {
          const bool is_far = lines[r].fitted && points[i].azimuth_weight > 0.0;
          if (is_far) {
            far_sample.push_back(sample.size());
            far_distances.push_back(distance_to_line(points[i], lines[r]));
            off += far_distances.back() > 1.0;
          }
          sample.push_back(points[i]);
          sample_row.push_back(static_cast<uint32_t>(r));
        }
      }
    }
    if (fitted && 2 * off <= far_sample.size()) {
      sample.clear();
    }
  }
  Frame other;
  bool much_better = false;  // than the frame of the cloud
  if (!sample.empty()) {
    std::vector<double> distances;
    if (!std::isfinite(fitFrame(sample, sample_row, columns, lines, fitted, input, other, distances))) {
      sample.clear();
    } else if (fitted) {
      std::vector<double> other_distances;  // of the same points
      for (const size_t i : far_sample) {
        other_distances.push_back(distances[i]);
      }
      much_better = median(other_distances) < kOtherFrameOnly * median(far_distances);
    }
  }
  // 4. the same with the distances as numbers of range steps
  const auto fit_steps = [&](V6SpinModel& in_steps) {
    std::vector<double> range_of_unit(height, 0.0);  // mm per unit of the distance along the line of a row
    const auto range = [&](size_t r, const std::array<double, 3>& q) {  // of an unrotated point
      const Line& line = lines[r];
      return range_of_unit[r] *
             ((q[0] - line.origin[0]) * line.direction[0] + (q[1] - line.origin[1]) * line.direction[1] +
              (q[2] - line.origin[2]) * line.direction[2]);
    };
    const auto set_unit = [&](size_t r) {
      const auto& d = lines[r].direction;
      range_of_unit[r] =
          1000.0 / (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) *
          std::hypot(d[0] / input.inv_resolution[0], d[1] / input.inv_resolution[1], d[2] / input.inv_resolution[2]);
    };
    std::vector<double> sample;
    std::vector<size_t> sample_start = {0};
    for (size_t r = 0; r < height; r += height / 32 + 1) {
      set_unit(r);
      unrotate_row(r);
      for (const auto& q : turned) {
        sample.push_back(range(r, q));
      }
      sample_start.push_back(sample.size());
    }
    const double steps_per_mm = findRangeSteps(sample, sample_start);
    if (steps_per_mm > 0.0) {
      // The offset of the steps of each row is the circular mean of the ranges modulo a step.
      const auto count_steps = [&](size_t r) {
        set_unit(r);
        std::complex<double> sum = 0.0;
        const size_t stride = turned.size() / 256 + 1;
        for (size_t k = 0; k < turned.size(); k += stride) {
          sum += std::polar(1.0, 2.0 * std::numbers::pi * steps_per_mm * range(r, turned[k]));
        }
        const double offset = std::arg(sum) / (2.0 * std::numbers::pi);
        for (size_t k = 0; k < turned.size(); ++k) {
          points[row_start[r] + k].distance = std::nearbyint(steps_per_mm * range(r, turned[k]) - offset);
        }
      };
      if (fit_rounds(kStepRounds, true, count_steps) && to_fixed_point(true, in_steps)) {
        in_steps.in_steps = true;
      }
    }
  };
  if (fitted && in_steps && input.distance.empty() && !much_better) {
    fit_steps(*in_steps);
  }
  if (sample.empty()) {
    return fitted;
  }

  // 5. the same for the points as the sensor saw them. Then the points far from the lines are other ones than before,
  // such as returns from two surfaces: they are left out.
  const auto fit_other_frame = [&] {
    frame = other;
    for (Point& p : points) {
      const std::array<double, 3> v = {p.x, p.y, p.z};
      const auto m = frame.back(
          v[v6SpinCoordinate(frame.axis, 0)], v[v6SpinCoordinate(frame.axis, 1)], v[v6SpinCoordinate(frame.axis, 2)],
          timeOf(p.column, width));
      const double distance = std::hypot(m[0], m[1]);
      p = {m[0], m[1], m[2], p.column, 0.0, distance > input.inv_resolution[0] ? 1.0 / distance : 0.0};
    }
    if (!fit_azimuths()) {
      return false;
    }
    std::vector<double> sorted;
    for (int trim = 0; trim < kTrims; ++trim) {
      if (!fit_rounds(3, false, [](size_t) {})) {
        return false;
      }
      sorted.clear();
      for (size_t r = 0; r < height; ++r) {
        for (size_t i = row_start[r]; i < row_start[r + 1]; ++i) {
          points[i].distance = distance_to_line(points[i], lines[r]);
          sorted.push_back(points[i].distance);
        }
      }
      if (sorted.empty()) {
        return false;
      }
      const double limit = 3.0 * median(sorted) + 0.05;
      size_t kept = 0;
      for (size_t r = 0, i = 0; r < height; ++r) {
        for (const size_t end = row_start[r + 1]; i < end; ++i) {
          if (points[i].distance <= limit) {
            points[kept++] = points[i];
          }
        }
        row_start[r + 1] = kept;
      }
      points.resize(kept);
    }
    return fit_rounds(3, false, [](size_t) {}) && to_fixed_point(false, *other_frame);
  };
  const auto before = much_better ? std::optional(std::tuple(points, row_start, columns, lines)) : std::nullopt;
  if (fit_other_frame()) {
    if (much_better) {
      model = {};
    }
    if (other_in_steps) {
      fit_steps(*other_in_steps);
    }
  } else if (much_better && in_steps) {  // the model of the frame of the cloud is all there is: with its range steps
    std::tie(points, row_start, columns, lines) = *before;
    frame = {};
    fit_steps(*in_steps);
  }
  return fitted;
}

namespace {

// sin(2 pi k / 4096) scaled by 2^30, for k in [0, 4096 + 1024]: also the cosine, 1024 entries on. Computed by the
// compiler with sums and products only, so that every platform has the same table.
constexpr size_t kSineQuarter = 1024;
constexpr std::array<int32_t, 5 * kSineQuarter + 1> kSine = [] {
  std::array<int32_t, 5 * kSineQuarter + 1> table{};
  for (size_t k = 0; k <= kSineQuarter; ++k) {
    const double x = 6.283185307179586 * static_cast<double>(k) / 4096.0;
    double term = x, sum = x;
    for (int n = 1; n < 12; ++n) {
      term *= -x * x / static_cast<double>((2 * n) * (2 * n + 1));
      sum += term;
    }
    table[k] = static_cast<int32_t>(sum * 0x1p30 + 0.5);
  }
  for (size_t k = kSineQuarter + 1; k < table.size(); ++k) {
    table[k] = k <= 2 * kSineQuarter ? table[2 * kSineQuarter - k] : -table[k - 2 * kSineQuarter];
  }
  return table;
}();

// The points that tell the places of the rings, and the rounds of the power iteration.
constexpr size_t kPlacePoints = 32768;
constexpr int kPlaceRounds = 100;

}  // namespace

void V6RingGrid::setPlaces(const std::vector<int32_t>& places_of_rings, int32_t step) {
  places = places_of_rings;
  back_step = step;
  ring_of_slot.resize(places.size());
  for (size_t ring = 0; ring < places.size(); ++ring) {
    ring_of_slot[static_cast<size_t>(places[ring])] = static_cast<int32_t>(ring);
  }
}

void V6RingGrid::resize(std::vector<int32_t>& values, size_t n) {
  values.resize(n + 4);
  std::fill_n(values.begin() + static_cast<std::ptrdiff_t>(n), 4, 0);
}

std::pair<int32_t, int32_t> V6RingGrid::findColumns(size_t n, int32_t first) {
  resize(column, n);
  if (!places.empty()) {
    resize(slot, n);
    for (size_t i = 0; i < n; ++i) {
      slot[i] = places[static_cast<size_t>(row[i])];
    }
  }
  const int32_t* const place = slots();
  const int32_t to_before = places.empty() ? kMaxRings : static_cast<int32_t>(places.size()) - back_step;
  int32_t at = first, low = first, high = first;
  column[0] = first;
  size_t i = 1;
#if defined(CLOUDINI_SSE41)
  const __m128i next4 = _mm_set1_epi32(1 - back_step), before4 = _mm_set1_epi32(to_before - 1);
  __m128i at4 = _mm_set1_epi32(first), low4 = at4, high4 = at4;
  for (; i + 4 <= n; i += 4) {
    const __m128i step = _mm_sub_epi32(
        _mm_loadu_si128(reinterpret_cast<const __m128i*>(place + i)),
        _mm_loadu_si128(reinterpret_cast<const __m128i*>(place + i - 1)));
    __m128i add = _mm_sub_epi32(_mm_cmpgt_epi32(step, before4), _mm_cmpgt_epi32(next4, step));  // -1, 0 or 1
    add = _mm_add_epi32(add, _mm_slli_si128(add, 4));
    at4 = _mm_add_epi32(at4, _mm_add_epi32(add, _mm_slli_si128(add, 8)));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(&column[i]), at4);
    low4 = _mm_min_epi32(low4, at4), high4 = _mm_max_epi32(high4, at4);
    at4 = _mm_shuffle_epi32(at4, 0xFF);
  }
  alignas(16) int32_t lows[4], highs[4];
  _mm_store_si128(reinterpret_cast<__m128i*>(lows), low4);
  _mm_store_si128(reinterpret_cast<__m128i*>(highs), high4);
  low = *std::min_element(lows, lows + 4), high = *std::max_element(highs, highs + 4);
  at = _mm_cvtsi128_si32(at4);
#endif
  for (; i < n; ++i) {
    const int32_t step = place[i] - place[i - 1];
    at += (step <= -back_step) - (step >= to_before);
    column[i] = at;
    low = std::min(low, at), high = std::max(high, at);
  }
  return {low, high};
}

std::vector<int32_t> findRingPlaces(std::span<const int32_t> rings, size_t height) {
  const size_t n = std::min(rings.size(), kPlacePoints);
  std::vector<double> count(height, 0.0);
  for (size_t i = 0; i < n; ++i) {
    count[static_cast<size_t>(rings[i])] += 1.0;
  }
  // The ring with the most points has one in nearly every firing: that tells the points in a firing. How often a ring
  // follows another within 3/8 of that, less how often the other follows it, is a wave along the circle of the rings.
  const double firing = static_cast<double>(n) / *std::max_element(count.begin(), count.end());
  const size_t reach = std::clamp<size_t>(static_cast<size_t>(0.375 * firing), 1, height);
  std::vector<double> follows(height * height, 0.0);  // [a * height + b]: b after a
  for (size_t i = 0; i < n; ++i) {
    double* const after = &follows[static_cast<size_t>(rings[i]) * height];
    for (size_t k = i + 1; k < std::min(n, i + 1 + reach); ++k) {
      after[static_cast<size_t>(rings[k])] += 1.0;
    }
  }
  // The angles of the rings are those of the eigenvector z of the largest eigenvalue of the Hermitian matrix i * S,
  // S[a, b] = (follows[b, a] - follows[a, b]) / sqrt(count[a] * count[b]), found by power iteration. The eigenvalues
  // come in pairs of both signs: a multiple of the identity makes the positive one the largest.
  std::vector<double> matrix(height * height, 0.0);
  double shift = 0.0;
  for (size_t a = 0; a < height; ++a) {
    double sum = 0.0;
    for (size_t b = 0; b < height; ++b) {
      const double norm = std::sqrt(count[a] * count[b]);
      const double value = norm > 0.0 ? (follows[b * height + a] - follows[a * height + b]) / norm : 0.0;
      matrix[a * height + b] = value;
      sum += std::fabs(value);
    }
    shift = std::max(shift, sum);
  }
  std::vector<double> re(height), im(height), next_re(height), next_im(height);
  for (size_t a = 0; a < height; ++a) {
    re[a] = count[a] > 0.0 ? std::cos(static_cast<double>(a * a)) : 0.0;  // any start but an unlucky one
    im[a] = count[a] > 0.0 ? std::sin(static_cast<double>(a * a)) : 0.0;
  }
  for (int round = 0; round < kPlaceRounds; ++round) {
    double square = 0.0;
    for (size_t a = 0; a < height; ++a) {
      double sum_re = 0.0, sum_im = 0.0;
      for (size_t b = 0; b < height; ++b) {
        sum_re += matrix[a * height + b] * re[b], sum_im += matrix[a * height + b] * im[b];
      }
      next_re[a] = shift * re[a] - sum_im, next_im[a] = shift * im[a] + sum_re;
      square += next_re[a] * next_re[a] + next_im[a] * next_im[a];
    }
    const double scale = square > 0.0 ? 1.0 / std::sqrt(square) : 0.0;
    for (size_t a = 0; a < height; ++a) {
      re[a] = next_re[a] * scale, im[a] = next_im[a] * scale;
    }
  }
  // the first ring of the cloud starts a firing; rings without points come last
  const auto start = static_cast<size_t>(rings[0]);
  std::vector<double> turn(height);
  for (size_t a = 0; a < height; ++a) {
    const double angle = std::atan2(im[a] * re[start] - re[a] * im[start], re[a] * re[start] + im[a] * im[start]);
    turn[a] = a == start ? -1.0 : count[a] == 0.0 ? 10.0 : angle < 0.0 ? angle + 2.0 * std::numbers::pi : angle;
  }
  std::vector<int32_t> order(height);
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](int32_t a, int32_t b) {
    return turn[static_cast<size_t>(a)] < turn[static_cast<size_t>(b)];
  });
  // Neighbours that are close to each other may still be the wrong way round.
  bool changed = true;
  for (size_t round = 0; round < height && changed; ++round) {
    changed = false;
    for (size_t k = 2; k < height; ++k) {  // the first one stays
      const auto a = static_cast<size_t>(order[k - 1]), b = static_cast<size_t>(order[k]);
      if (follows[b * height + a] > follows[a * height + b]) {
        std::swap(order[k - 1], order[k]);
        changed = true;
      }
    }
  }
  std::vector<int32_t> places(height);
  for (size_t place = 0; place < height; ++place) {
    places[static_cast<size_t>(order[place])] = static_cast<int32_t>(place);
  }
  return places;
}

bool RefitV6SpinColumns(const V6SpinInput& input, V6SpinModel& model, const V6RingGrid* grid) {
  const size_t width = input.width;
  std::vector<float> sum_c(width, 0.0f), sum_s(width, 0.0f);
  std::array<float, 3> inv;
  for (size_t axis = 0; axis < 3; ++axis) {
    inv[axis] = static_cast<float>(input.inv_resolution[axis]);
  }
  const auto load = [](const uint8_t* ptr) {
    float value;
    std::memcpy(&value, ptr, sizeof(value));
    return value;
  };
  const float near = inv[0] * inv[0], far = static_cast<float>(kSpinMaxQuantized * kSpinMaxQuantized);  // 1 m
  // The point at distance d of the line of its row has |O + d * D| = |p|: that gives d without the azimuth.
  struct Row {
    float ox, oy, dx, dy, inv_dd, middle, rest;
    bool used;
  };
  const size_t rows_step = input.height / kRefitRows + 1;
  std::vector<Row> rows(input.height);
  for (size_t r = 0; r < input.height; ++r) {
    const V6SpinRow& row = model.rows[r];
    std::array<double, 3> o, d;
    double oo = 0.0, od = 0.0, dd = 0.0;
    for (size_t axis = 0; axis < 3; ++axis) {
      o[axis] = static_cast<double>(row.origin[axis]) * 0x1p-12;
      d[axis] = std::ldexp(static_cast<double>(row.direction[axis]), model.scale - 30);
      oo += o[axis] * o[axis], od += o[axis] * d[axis], dd += d[axis] * d[axis];
    }
    // a row without a line says nothing about the azimuths
    const bool used = r % rows_step == 0 && row.fitted && dd > 0.0;
    dd = used ? dd : 1.0;
    rows[r] = {
        static_cast<float>(o[0]),
        static_cast<float>(o[1]),
        static_cast<float>(d[0]),
        static_cast<float>(d[1]),
        static_cast<float>(1.0 / dd),
        static_cast<float>(-od / dd),
        static_cast<float>((od * od / dd - oo) / dd),
        used};
  }
  const std::array<float, 3> centre = model.centreSteps();
  const auto add_point = [&](const uint8_t* ptr, const Row& row, size_t c) {
    float x = load(ptr + input.offset[0]) * inv[0], y = load(ptr + input.offset[1]) * inv[1];
    float z = load(ptr + input.offset[2]) * inv[2];
    if (model.has_motion) {
      const auto m = model.motion_back[c].back({x, y, z});
      x = m[0], y = m[1], z = m[2];
    } else {
      x -= centre[0], y -= centre[1], z -= centre[2];
    }
    const float xy = x * x + y * y, pp = xy + z * z;
    const float square = pp * row.inv_dd + row.rest;
    if (!(xy > near && pp < far && square > 0.0f)) {  // or NaN
      return;
    }
    const float distance = row.middle + std::sqrt(square);
    const float mx = row.ox + distance * row.dx, my = row.oy + distance * row.dy, weight = 1.0f / xy;
    sum_c[c] += weight * (x * mx + y * my);
    sum_s[c] += weight * (y * mx - x * my);
  };
  // A missing return, which is not where the sensor is. NaN and infinite coordinates fail the comparisons below.
  const auto is_zero = [&](const uint8_t* ptr) {
    return load(ptr + input.offset[0]) == 0.0f && load(ptr + input.offset[1]) == 0.0f &&
           load(ptr + input.offset[2]) == 0.0f;
  };
  // the points of a ring grid in the rows in use
  thread_local std::vector<uint32_t> of_used_rows;
  if (grid) {
    const size_t count = grid->row.size() - 4;
    of_used_rows.resize(count);
    size_t found = 0;
    for (size_t i = 0; i < count; ++i) {  // without branches on the row, hard to predict
      of_used_rows[found] = static_cast<uint32_t>(i);
      found += rows[static_cast<size_t>(grid->row[i])].used;
    }
    of_used_rows.resize(found);
  }
  // visit(point, row, column) for the points of the rows in use
  const auto visit_points = [&](auto&& visit) {
    if (grid) {
      for (const uint32_t i : of_used_rows) {
        const uint8_t* ptr = input.points + i * input.point_step;
        if (!is_zero(ptr)) {
          visit(ptr, static_cast<size_t>(grid->row[i]), static_cast<size_t>(grid->column[i]));
        }
      }
      return;
    }
    for (size_t r = 0; r < input.height; r += rows_step) {
      const uint8_t* ptr = input.points + r * width * input.point_step;
      for (size_t c = 0; c < width && rows[r].used; ++c, ptr += input.point_step) {
        if (!is_zero(ptr)) {
          visit(ptr, r, c);
        }
      }
    }
  };
  std::vector<Rotation> columns(width);
  const auto fit_columns = [&] {
    std::fill(sum_c.begin(), sum_c.end(), 0.0f);
    std::fill(sum_s.begin(), sum_s.end(), 0.0f);
    visit_points([&](const uint8_t* ptr, size_t r, size_t c) { add_point(ptr, rows[r], c); });
    for (size_t c = 0; c < width; ++c) {
      columns[c] = {static_cast<double>(sum_c[c]), static_cast<double>(sum_s[c])};
    }
    return finishColumns(columns);
  };
  if (model.has_motion) {
    // First the motion of this cloud, from some of its points: with that of the last one the azimuths are nearly right.
    model.cos.resize(width);
    model.sin.resize(width);
    setV6SpinMotionBack(model);
    // solveFrame uses only some of the columns: when all these have points, the others are not needed.
    const size_t columns_step = (width + kMotionColumns - 1) / kMotionColumns;
    std::vector<uint8_t> sampled(width, 0);
    for (size_t c = 0; c < width; c += columns_step) {
      sampled[c] = 1;
    }
    visit_points([&](const uint8_t* ptr, size_t r, size_t c) {
      if (sampled[c]) {
        add_point(ptr, rows[r], c);
      }
    });
    bool all_known = true;
    for (size_t c = 0; c < width; c += columns_step) {
      columns[c] = {static_cast<double>(sum_c[c]), static_cast<double>(sum_s[c])};
      all_known &= normalize(columns[c]);
    }
    if (!all_known && !fit_columns()) {
      return false;
    }
    std::vector<Line> lines(input.height);
    for (size_t r = 0; r < input.height; ++r) {
      double norm = 0.0;
      for (size_t axis = 0; axis < 3; ++axis) {
        lines[r].origin[axis] = static_cast<double>(model.rows[r].origin[axis]) * 0x1p-12;
        lines[r].direction[axis] = static_cast<double>(model.rows[r].direction[axis]);
        norm += lines[r].direction[axis] * lines[r].direction[axis];
      }
      for (double& value : lines[r].direction) {
        value /= norm > 0.0 ? std::sqrt(norm) : 1.0;
      }
    }
    Frame frame;
    frame.axis = model.axis;
    frame.centre_z = static_cast<double>(model.centre[2]) * 0x1p-12;
    for (size_t k = 0; k < Frame::kCentre; ++k) {
      frame.value[k] = static_cast<double>(model.centre[k]) * 0x1p-12;
    }
    for (size_t k = 0; k < model.motion.speed.size(); ++k) {
      frame.value[Frame::kCentre + k] = static_cast<double>(model.motion.speed[k]) * 0x1p-12;
    }
    for (size_t k = 0; k < model.motion.tilt.size(); ++k) {
      frame.value[Frame::kCentre + model.motion.speed.size() + k] = static_cast<double>(model.motion.tilt[k]) * 0x1p-30;
    }
    std::vector<Point> points;
    std::vector<uint32_t> point_row;
    visit_points([&](const uint8_t* ptr, size_t r, size_t c) {
      if (!sampled[c] || (r / rows_step) % ((kRefitRows + kMotionRows - 1) / kMotionRows) != 0) {
        return;
      }
      std::array<double, 3> v;
      for (size_t axis = 0; axis < 3; ++axis) {
        v[axis] = static_cast<double>(load(ptr + input.offset[axis])) * input.inv_resolution[axis];
      }
      if (std::hypot(v[0] - frame.value[0], v[1] - frame.value[1]) > input.inv_resolution[0] &&
          v[0] * v[0] + v[1] * v[1] + v[2] * v[2] < kSpinMaxQuantized * kSpinMaxQuantized) {
        points.push_back({v[0], v[1], v[2], static_cast<uint32_t>(c), 0.0, 0.0});
        point_row.push_back(static_cast<uint32_t>(r));
      }
    });
    if (!std::isfinite(solveFrame(points, point_row, columns, lines, /*free_rows=*/false, Frame::kSize, frame)) ||
        !setFrame(frame, model)) {
      return false;
    }
    setV6SpinMotionBack(model);
  }
  if (!fit_columns()) {
    return false;
  }
  storeColumns(columns, model);
  return true;
}

V6CosSin v6CosSin(uint32_t angle) {
  const size_t index = angle >> 20;
  const int64_t fraction = angle & 0xFFFFFu;
  const auto at = [fraction](const int32_t* entry) {
    const int64_t step = int64_t{entry[1]} - entry[0];
    return static_cast<int32_t>((entry[0] + ((step * fraction) >> 20) + 32) >> 6);
  };
  return {at(&kSine[index + kSineQuarter]), at(&kSine[index])};
}

void setV6SpinColumns(const V6SpinColumnTable& table, V6SpinModel& model) {
  model.sin.resize(model.cos.size());
  for (size_t c = 0; c < model.cos.size(); ++c) {  // modulo a turn: any values are right
    uint64_t angle = static_cast<uint64_t>(table.start) + ((static_cast<uint64_t>(table.step) * c) >> 8);
    if (!table.residuals.empty()) {
      angle += static_cast<uint64_t>(table.residuals[c]) << table.shift;
    }
    const V6CosSin value = v6CosSin(static_cast<uint32_t>(angle));
    model.cos[c] = value.cos;
    model.sin[c] = value.sin;
  }
  setV6SpinCosSin(model);
  setV6SpinMotion(model);
}

std::vector<V6SpinColumnTable> stepV6SpinColumns(const V6SpinModel& model, std::initializer_list<int> shifts) {
  const size_t width = model.cos.size();
  std::vector<double> turns(width);  // continuous
  std::vector<double> scratch(width);
  for (size_t c = 0; c < width; ++c) {
    turns[c] = std::atan2(double(model.sin[c]), double(model.cos[c])) / 6.283185307179586;
    if (c > 0) {
      scratch[c - 1] = turns[c] - turns[c - 1];
      scratch[c - 1] -= std::nearbyint(scratch[c - 1]);
    }
  }
  double step = width > 1 ? median(std::span(scratch).first(width - 1)) : 0.0;
  for (size_t c = 1; c < width; ++c) {  // whole turns: the ones nearest to the step before
    turns[c] += std::nearbyint(turns[c - 1] + step - turns[c]);
  }
  // A line through the columns near the median one: a few may have their azimuth from few points.
  double start = 0.0;
  for (int round = 0; round < 5; ++round) {
    for (size_t c = 0; c < width; ++c) {
      scratch[c] = turns[c] - step * static_cast<double>(c);
    }
    const double middle = median(scratch);
    for (double& value : scratch) {
      value = std::fabs(value - middle);
    }
    const double limit = std::max(3.0 * median(scratch), 1e-9);
    double n = 0.0, sum_c = 0.0, sum_t = 0.0;
    const auto near = [&](size_t c) { return std::fabs(turns[c] - step * static_cast<double>(c) - middle) <= limit; };
    for (size_t c = 0; c < width; ++c) {
      if (near(c)) {
        n += 1.0, sum_c += static_cast<double>(c), sum_t += turns[c];
      }
    }
    const double mean_c = sum_c / n, mean_t = sum_t / n;
    double cc = 0.0, ct = 0.0;
    for (size_t c = 0; c < width; ++c) {
      if (near(c)) {
        const double dc = static_cast<double>(c) - mean_c;
        cc += dc * dc, ct += dc * (turns[c] - mean_t);
      }
    }
    const double before = std::exchange(step, cc > 0.0 ? ct / cc : step);
    start = mean_t - step * mean_c;
    if (step == before) {
      break;  // the next rounds would do the same
    }
  }
  std::vector<V6SpinColumnTable> tables;
  for (const int shift : shifts) {
    V6SpinColumnTable& table = tables.emplace_back();
    table.kind = shift < 0 ? V6SpinColumns::Step : V6SpinColumns::StepResiduals;
    table.start = std::llrint(start * 0x1p32);
    table.step = std::llrint(step * 0x1p40);
    if (shift >= 0) {
      table.shift = shift;
      table.residuals.resize(width);
      for (size_t c = 0; c < width; ++c) {
        const double base = static_cast<double>(table.start) +
                            std::floor(static_cast<double>(table.step) * static_cast<double>(c) * 0x1p-8);
        table.residuals[c] = std::llrint(std::ldexp(turns[c] * 0x1p32 - base, -shift));
      }
    }
  }
  return tables;
}

void roundV6SpinRows(V6SpinModel& model, int origin_shift, int direction_shift) {
  const auto round = [](int64_t& value, int shift) {
    value = shift == 0 ? value : ((value + (int64_t{1} << (shift - 1))) >> shift) * (int64_t{1} << shift);
  };
  for (V6SpinRow& row : model.rows) {
    for (size_t axis = 0; axis < 3; ++axis) {
      round(row.origin[axis], origin_shift);
      round(row.direction[axis], direction_shift);
    }
  }
}

}  // namespace Cloudini::detail
