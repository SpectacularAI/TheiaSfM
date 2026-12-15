// Copyright (C) 2014 The Regents of the University of California (Regents).
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above
//       copyright notice, this list of conditions and the following
//       disclaimer in the documentation and/or other materials provided
//       with the distribution.
//
//     * Neither the name of The Regents or University of California nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Please contact the author of this library if you have any questions.
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/sfm/estimators/estimate_relative_pose.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <limits>
#include <memory>
#include <vector>

#include "theia/matching/feature_correspondence.h"
#include "theia/sfm/create_and_initialize_ransac_variant.h"
#include "theia/sfm/pose/essential_matrix_utils.h"
#include "theia/sfm/pose/five_point_relative_pose.h"
#include "theia/sfm/pose/util.h"
#include "theia/sfm/triangulation/triangulation.h"
#include "theia/solvers/estimator.h"
#include "theia/solvers/sample_consensus_estimator.h"
#include "theia/util/util.h"

namespace theia {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

// Symmetric two-view squared angular error for a point at infinity (zero
// parallax) under `rotation` on S^2. Equals 2 * sin^2(theta / 2) ~= 0.5 * theta^2
// for unit bearing vectors, matching spherical SquaredSampsonDistance at the
// zero-parallax boundary.
double SquaredInfinityBearingError(
    const BearingCorrespondence& correspondence,
    const Matrix3d& rotation) {
  return 0.5 *
      (rotation * correspondence.bearing1 - correspondence.bearing2)
          .squaredNorm();
}

// An estimator for computing the relative pose from 5 unit bearing-vector
// correspondences on S^2.
class RelativePoseEstimator
    : public Estimator<BearingCorrespondence, RelativePose> {
 public:
  explicit RelativePoseEstimator(const double error_thresh)
      : error_thresh_(error_thresh) {}

  // 5 correspondences are needed to determine an essential matrix and thus a
  // relative pose..
  double SampleSize() const { return 5; }

  // Estimates candidate relative poses from correspondences.
  bool EstimateModel(const std::vector<BearingCorrespondence>& correspondences,
                     std::vector<RelativePose>* relative_poses) const {
    std::vector<Vector3d> image1_bearings, image2_bearings;
    image1_bearings.reserve(correspondences.size());
    image2_bearings.reserve(correspondences.size());
    for (size_t i = 0; i < correspondences.size(); i++) {
      image1_bearings.emplace_back(correspondences[i].bearing1);
      image2_bearings.emplace_back(correspondences[i].bearing2);
    }

    std::vector<Matrix3d> essential_matrices;
    if (!FivePointRelativePose(image1_bearings,
                               image2_bearings,
                               &essential_matrices)) {
      return false;
    }

    relative_poses->reserve(essential_matrices.size() * 4);
    for (const Eigen::Matrix3d& essential_matrix : essential_matrices) {
      Matrix3d rotation1, rotation2;
      Vector3d translation;
      DecomposeEssentialMatrix(
          essential_matrix, &rotation1, &rotation2, &translation);
      const Matrix3d rotations[4] = {
          rotation1, rotation1, rotation2, rotation2};
      const Vector3d positions[4] = {
          -rotation1.transpose() * translation,
          rotation1.transpose() * translation,
          -rotation2.transpose() * translation,
          rotation2.transpose() * translation};

      // Count points either strictly in front of both cameras or consistent
      // with infinity so sub-pixel noise on distant points neither rejects the
      // sample nor flips the translation sign vote.
      int valid_counts[4] = {0, 0, 0, 0};
      int strict_front_counts[4] = {0, 0, 0, 0};
      for (const BearingCorrespondence& correspondence : correspondences) {
        const bool at_infinity_for_rotation[2] = {
            SquaredInfinityBearingError(correspondence, rotation1) <
                error_thresh_,
            SquaredInfinityBearingError(correspondence, rotation2) <
                error_thresh_};
        for (int i = 0; i < 4; i++) {
          const bool in_front = IsTriangulatedPointInFrontOfCameras(
              correspondence, rotations[i], positions[i]);
          const bool at_infinity = at_infinity_for_rotation[i / 2];
          if (in_front || at_infinity) {
            ++valid_counts[i];
          }
          if (in_front && !at_infinity) {
            ++strict_front_counts[i];
          }
        }
      }

      int best_valid_count = 0;
      int best_strict_front_count = 0;
      for (int i = 0; i < 4; i++) {
        if (valid_counts[i] > best_valid_count ||
            (valid_counts[i] == best_valid_count &&
             strict_front_counts[i] > best_strict_front_count)) {
          best_valid_count = valid_counts[i];
          best_strict_front_count = strict_front_counts[i];
        }
      }

      if (best_valid_count >= 4) {
        for (int i = 0; i < 4; i++) {
          if (valid_counts[i] == best_valid_count &&
              strict_front_counts[i] == best_strict_front_count) {
            RelativePose relative_pose;
            relative_pose.essential_matrix = essential_matrix;
            relative_pose.rotation = rotations[i];
            relative_pose.position = positions[i];
            relative_poses->push_back(relative_pose);
          }
        }
      }
    }
    return relative_poses->size() > 0;
  }

  // The error for a correspondence given a model. Uses spherical squared
  // Sampson error for points in front of both cameras, and spherical
  // point-at-infinity error when noisy parallax is zero or negative.
  double Error(const BearingCorrespondence& correspondence,
               const RelativePose& relative_pose) const {
    if (IsTriangulatedPointInFrontOfCameras(correspondence,
                                            relative_pose.rotation,
                                            relative_pose.position)) {
      return SquaredSphericalSampsonDistance(relative_pose.essential_matrix,
                                             correspondence.bearing1,
                                             correspondence.bearing2);
    }
    const double infinity_error = SquaredInfinityBearingError(
        correspondence, relative_pose.rotation);
    if (infinity_error >= error_thresh_) {
      return infinity_error;
    }
    return std::max(
        infinity_error,
        SquaredSphericalSampsonDistance(relative_pose.essential_matrix,
                                        correspondence.bearing1,
                                        correspondence.bearing2));
  }

 private:
  const double error_thresh_;
  DISALLOW_COPY_AND_ASSIGN(RelativePoseEstimator);
};

}  // namespace

bool EstimateRelativePose(
    const RansacParameters& ransac_params,
    const RansacType& ransac_type,
    const std::vector<BearingCorrespondence>& bearing_correspondences,
    RelativePose* relative_pose,
    RansacSummary* ransac_summary) {
  RelativePoseEstimator relative_pose_estimator(ransac_params.error_thresh);
  std::unique_ptr<SampleConsensusEstimator<RelativePoseEstimator> > ransac =
      CreateAndInitializeRansacVariant(ransac_type,
                                       ransac_params,
                                       relative_pose_estimator);
  // Estimate the relative pose.
  return ransac->Estimate(bearing_correspondences,
                          relative_pose,
                          ransac_summary);
}

bool EstimateRelativePose(
    const RansacParameters& ransac_params,
    const RansacType& ransac_type,
    const std::vector<FeatureCorrespondence>& normalized_correspondences,
    RelativePose* relative_pose,
    RansacSummary* ransac_summary) {
  std::vector<BearingCorrespondence> bearing_correspondences;
  bearing_correspondences.reserve(normalized_correspondences.size());
  for (const FeatureCorrespondence& correspondence :
       normalized_correspondences) {
    bearing_correspondences.emplace_back(
        correspondence.feature1.homogeneous().normalized(),
        correspondence.feature2.homogeneous().normalized());
  }
  return EstimateRelativePose(ransac_params,
                              ransac_type,
                              bearing_correspondences,
                              relative_pose,
                              ransac_summary);
}

}  // namespace theia
