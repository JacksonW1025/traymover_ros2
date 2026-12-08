#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace lidar_localization
{

struct DisplayMapFilterResult
{
  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
  std::string method{"none"};
  double a{0.0};
  double b{0.0};
  double c{0.0};
  size_t original_size{0};
  size_t kept_size{0};
};

inline double estimateHistogramFloorZ(const std::vector<double> & z_values)
{
  if (z_values.empty()) {
    return 0.0;
  }
  std::vector<double> sorted = z_values;
  std::sort(sorted.begin(), sorted.end());
  const size_t n = sorted.size();
  const double z_low = sorted[static_cast<size_t>(0.01 * static_cast<double>(n - 1))];
  const double z_high = sorted[static_cast<size_t>(0.35 * static_cast<double>(n - 1))];
  const double fallback = sorted[static_cast<size_t>(0.05 * static_cast<double>(n - 1))];
  if (!std::isfinite(z_low) || !std::isfinite(z_high) || z_high <= z_low + 1e-6) {
    return fallback;
  }
  const double bin_size = 0.10;
  const size_t num_bins = std::max<size_t>(
    1, static_cast<size_t>(std::ceil((z_high - z_low) / bin_size)));
  std::vector<size_t> counts(num_bins, 0);
  for (double z : sorted) {
    if (z < z_low || z > z_high) {
      continue;
    }
    const size_t idx = std::min(
      num_bins - 1, static_cast<size_t>((z - z_low) / bin_size));
    ++counts[idx];
  }
  const auto best_it = std::max_element(counts.begin(), counts.end());
  if (best_it == counts.end() || *best_it == 0) {
    return fallback;
  }
  const size_t best_idx = static_cast<size_t>(best_it - counts.begin());
  return z_low + (static_cast<double>(best_idx) + 0.5) * bin_size;
}

inline bool fitDisplayGroundPlane(
  const std::vector<Eigen::Vector3d> & anchors,
  double & out_a, double & out_b, double & out_c)
{
  const size_t m = anchors.size();
  if (m < 12) {
    return false;
  }
  Eigen::Vector2d xy_mean = Eigen::Vector2d::Zero();
  for (const auto & p : anchors) {
    xy_mean.x() += p.x();
    xy_mean.y() += p.y();
  }
  xy_mean /= static_cast<double>(m);

  const double max_slope = std::tan(15.0 * M_PI / 180.0);
  const double dist_thresh = 0.25;
  const size_t min_inliers = std::max<size_t>(
    12, static_cast<size_t>(std::ceil(0.30 * static_cast<double>(m))));

  std::mt19937 rng(20260917);
  std::uniform_int_distribution<size_t> pick(0, m - 1);

  size_t best_inliers = 0;
  double best_neg_med = -std::numeric_limits<double>::infinity();
  double best_a = 0.0;
  double best_b = 0.0;
  double best_c = 0.0;
  std::vector<double> abs_res;
  abs_res.reserve(m);

  for (int iter = 0; iter < 300; ++iter) {
    const size_t i0 = pick(rng);
    const size_t i1 = pick(rng);
    const size_t i2 = pick(rng);
    if (i0 == i1 || i0 == i2 || i1 == i2) {
      continue;
    }
    Eigen::Matrix3d A;
    Eigen::Vector3d rhs;
    const size_t idx[3] = {i0, i1, i2};
    for (int k = 0; k < 3; ++k) {
      A(k, 0) = anchors[idx[k]].x() - xy_mean.x();
      A(k, 1) = anchors[idx[k]].y() - xy_mean.y();
      A(k, 2) = 1.0;
      rhs(k) = anchors[idx[k]].z();
    }
    if (std::abs(A.determinant()) < 1e-6) {
      continue;
    }
    const Eigen::Vector3d sol = A.fullPivLu().solve(rhs);
    const double a = sol(0);
    const double b = sol(1);
    const double c = sol(2) - a * xy_mean.x() - b * xy_mean.y();
    if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c)) {
      continue;
    }
    if (std::hypot(a, b) > max_slope) {
      continue;
    }
    const double inv_norm = 1.0 / std::sqrt(1.0 + a * a + b * b);
    size_t inliers = 0;
    size_t below = 0;
    abs_res.clear();
    for (const auto & p : anchors) {
      const double h = (p.z() - (a * p.x() + b * p.y() + c)) * inv_norm;
      if (h < -2.0 * dist_thresh) {
        ++below;
      }
      const double ah = std::abs(h);
      if (ah <= dist_thresh) {
        ++inliers;
        abs_res.push_back(ah);
      }
    }
    if (static_cast<double>(below) > 0.20 * static_cast<double>(m)) {
      continue;
    }
    if (inliers < min_inliers) {
      continue;
    }
    std::nth_element(
      abs_res.begin(), abs_res.begin() + abs_res.size() / 2, abs_res.end());
    const double neg_med = -abs_res[abs_res.size() / 2];
    if (inliers > best_inliers || (inliers == best_inliers && neg_med > best_neg_med)) {
      best_inliers = inliers;
      best_neg_med = neg_med;
      best_a = a;
      best_b = b;
      best_c = c;
    }
  }
  if (best_inliers < min_inliers) {
    return false;
  }

  // Refine with centered least squares over final inliers.
  for (int pass = 0; pass < 3; ++pass) {
    const double inv_norm = 1.0 / std::sqrt(1.0 + best_a * best_a + best_b * best_b);
    Eigen::Matrix3d ATA = Eigen::Matrix3d::Zero();
    Eigen::Vector3d ATb = Eigen::Vector3d::Zero();
    size_t count = 0;
    for (const auto & p : anchors) {
      const double h = std::abs(
        (p.z() - (best_a * p.x() + best_b * p.y() + best_c)) * inv_norm);
      if (h <= dist_thresh) {
        Eigen::Vector3d row(p.x() - xy_mean.x(), p.y() - xy_mean.y(), 1.0);
        ATA.noalias() += row * row.transpose();
        ATb.noalias() += row * p.z();
        ++count;
      }
    }
    if (count < min_inliers) {
      return false;
    }
    const Eigen::Vector3d sol = ATA.ldlt().solve(ATb);
    const double a = sol(0);
    const double b = sol(1);
    const double c = sol(2) - a * xy_mean.x() - b * xy_mean.y();
    if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) ||
      std::hypot(a, b) > max_slope)
    {
      return false;
    }
    best_a = a;
    best_b = b;
    best_c = c;
  }

  out_a = best_a;
  out_b = best_b;
  out_c = best_c;
  return true;
}

inline DisplayMapFilterResult filterDisplayMapAboveGround(
  const pcl::PointCloud<pcl::PointXYZI> & map_cloud,
  double max_height_above_ground)
{
  DisplayMapFilterResult result;
  result.original_size = map_cloud.size();
  result.cloud.reset(new pcl::PointCloud<pcl::PointXYZI>());

  if (map_cloud.empty() || !std::isfinite(max_height_above_ground) ||
    max_height_above_ground <= 0.0)
  {
    *result.cloud = map_cloud;
    result.kept_size = map_cloud.size();
    result.method = "disabled";
    return result;
  }

  // Deterministic subsample (<= 300k points) to estimate ground plane or floor Z.
  const size_t step = std::max<size_t>(1, map_cloud.size() / 300000);
  const double cell_size = 5.0;
  std::unordered_map<int64_t, std::vector<Eigen::Vector3d>> cells;
  std::vector<double> sampled_z;
  sampled_z.reserve(map_cloud.size() / step + 1);

  for (size_t i = 0; i < map_cloud.size(); i += step) {
    const auto & pt = map_cloud.points[i];
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    sampled_z.push_back(static_cast<double>(pt.z));
    const int64_t cx = static_cast<int64_t>(std::floor(pt.x / cell_size));
    const int64_t cy = static_cast<int64_t>(std::floor(pt.y / cell_size));
    const int64_t key = (cx << 32) ^ (cy & 0xffffffffLL);
    cells[key].emplace_back(pt.x, pt.y, pt.z);
  }

  std::vector<Eigen::Vector3d> anchors;
  anchors.reserve(cells.size());
  for (auto & kv : cells) {
    auto & pts = kv.second;
    if (pts.size() < 15) {
      continue;
    }
    const size_t k10 = static_cast<size_t>(0.10 * static_cast<double>(pts.size() - 1));
    const size_t k20 = static_cast<size_t>(0.20 * static_cast<double>(pts.size() - 1));
    std::nth_element(
      pts.begin(), pts.begin() + k10, pts.end(),
      [](const Eigen::Vector3d & u, const Eigen::Vector3d & v) {return u.z() < v.z();});
    const double z10 = pts[k10].z();
    std::nth_element(
      pts.begin() + k10, pts.begin() + k20, pts.end(),
      [](const Eigen::Vector3d & u, const Eigen::Vector3d & v) {return u.z() < v.z();});
    const double z20 = pts[k20].z();
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    size_t count = 0;
    for (const auto & p : pts) {
      if (p.z() >= z10 && p.z() <= z20) {
        sum += p;
        ++count;
      }
    }
    if (count > 0) {
      anchors.push_back(sum / static_cast<double>(count));
    }
  }

  double a = 0.0;
  double b = 0.0;
  double c = 0.0;
  if (fitDisplayGroundPlane(anchors, a, b, c)) {
    result.method = "ground-plane";
  } else {
    c = estimateHistogramFloorZ(sampled_z);
    result.method = "histogram-floor";
  }
  result.a = a;
  result.b = b;
  result.c = c;

  const double inv_norm = 1.0 / std::sqrt(1.0 + a * a + b * b);
  result.cloud->points.reserve(map_cloud.size());
  for (const auto & pt : map_cloud.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    const double height =
      (static_cast<double>(pt.z) - (a * pt.x + b * pt.y + c)) * inv_norm;
    if (height <= max_height_above_ground) {
      result.cloud->points.push_back(pt);
    }
  }

  if (result.cloud->points.empty()) {
    *result.cloud = map_cloud;
    result.method = "fallback-unfiltered";
  } else {
    result.cloud->width = static_cast<uint32_t>(result.cloud->points.size());
    result.cloud->height = 1;
    result.cloud->is_dense = true;
  }
  result.kept_size = result.cloud->size();
  return result;
}

}  // namespace lidar_localization
