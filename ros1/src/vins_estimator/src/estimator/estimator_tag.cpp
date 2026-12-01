#include "estimator.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <ros/ros.h>
#include <set>

namespace
{
double edgeLength(const std::array<Eigen::Vector2d, 4> &corners, int i)
{
    return (corners[(i + 1) % 4] - corners[i]).norm();
}

void poseToArray(const Eigen::Vector3d &position, const Eigen::Matrix3d &orientation, double *parameters)
{
    const Eigen::Quaterniond q(orientation);
    parameters[0] = position.x();
    parameters[1] = position.y();
    parameters[2] = position.z();
    parameters[3] = q.x();
    parameters[4] = q.y();
    parameters[5] = q.z();
    parameters[6] = q.w();
}

Eigen::Vector3d quaternionLog(Eigen::Quaterniond q)
{
    q.normalize();
    if (q.w() < 0.0)
        q.coeffs() *= -1.0;
    const double vector_norm = q.vec().norm();
    if (vector_norm < 1e-10)
        return 2.0 * q.vec();
    const double angle = 2.0 * std::atan2(vector_norm, std::max(0.0, q.w()));
    return angle * q.vec() / vector_norm;
}

double medianScalar(std::vector<double> values)
{
    if (values.empty())
        return std::numeric_limits<double>::quiet_NaN();
    const size_t middle = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + middle, values.end());
    double median = values[middle];
    if (values.size() % 2 == 0)
    {
        std::nth_element(values.begin(), values.begin() + middle - 1, values.end());
        median = 0.5 * (median + values[middle - 1]);
    }
    return median;
}

double confidenceFromScale(double scale)
{
    if (!std::isfinite(scale) || scale <= 0.0)
        return std::numeric_limits<double>::quiet_NaN();
    return 1.0 / (scale * scale);
}

double maxRelativeSigma(const Eigen::Vector3d &sigma, double reference)
{
    if (reference <= 0.0 || !sigma.allFinite())
        return 1.0;
    return std::max(1.0, (sigma.array() / reference).maxCoeff());
}
} // namespace

Eigen::Matrix<double, 2, 3> Estimator::tangentBasis(const Eigen::Vector3d &input_ray)
{
    const Eigen::Vector3d ray = input_ray.normalized();
    Eigen::Vector3d reference = std::abs(ray.z()) < 0.9 ? Eigen::Vector3d::UnitZ()
                                                       : Eigen::Vector3d::UnitX();
    const Eigen::Vector3d b1 = (reference - ray * ray.dot(reference)).normalized();
    const Eigen::Vector3d b2 = ray.cross(b1).normalized();
    Eigen::Matrix<double, 2, 3> basis;
    basis.row(0) = b1.transpose();
    basis.row(1) = b2.transpose();
    return basis;
}

void Estimator::inputTagDetections(const RawTagDetectionFrame &detections)
{
    if (!ENABLE_TAGS)
        return;
    std::lock_guard<std::mutex> lock(mBuf);
    tagDetectionBuf.push_back(detections);
    while (tagDetectionBuf.size() > 200)
        tagDetectionBuf.pop_front();
}

void Estimator::inputTagPosePrior(const TagPosePriorMeasurement &measurement)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE || !measurement.valid)
        return;
    std::lock_guard<std::mutex> lock(mBuf);
    tagPosePriorBuf.push_back(measurement);
    tagPosePriorHistory.push_back(measurement);
    while (tagPosePriorBuf.size() > 200)
        tagPosePriorBuf.pop_front();
    while (tagPosePriorHistory.size() > 2000)
        tagPosePriorHistory.pop_front();
}

bool Estimator::tagFrameReady(double timestamp)
{
    std::lock_guard<std::mutex> lock(mBuf);
    for (const auto &frame : tagDetectionBuf)
    {
        if (std::abs(frame.timestamp - timestamp) <= TAG_SYNC_TOLERANCE)
            return true;
        if (frame.timestamp > timestamp + TAG_SYNC_TOLERANCE)
            return true;
    }
    if (TAG_POSE_PRIOR_ENABLE)
    {
        for (const auto &measurement : tagPosePriorBuf)
        {
            if (std::abs(measurement.timestamp - timestamp) <= TAG_POSE_PRIOR_SYNC_TOLERANCE)
                return true;
            if (measurement.timestamp > timestamp + TAG_POSE_PRIOR_SYNC_TOLERANCE)
                return true;
        }
    }
    return false;
}

bool Estimator::tagPosePriorFrameReady(double timestamp)
{
    std::lock_guard<std::mutex> lock(mBuf);
    for (const auto &measurement : tagPosePriorBuf)
    {
        if (std::abs(measurement.timestamp - timestamp) <= TAG_POSE_PRIOR_SYNC_TOLERANCE)
            return true;
        if (measurement.timestamp > timestamp + TAG_POSE_PRIOR_SYNC_TOLERANCE)
            return true;
    }
    return false;
}

bool Estimator::convertTagDetection(const RawTagDetection &raw, double timestamp,
                                    TagObservation &observation) const
{
    if (raw.camera_index < 0 || raw.camera_index >= NUM_OF_CAM || !tag_map.find(raw.id))
        return false;
    if (raw.hamming > TAG_MAX_HAMMING || raw.decision_margin < TAG_MIN_DECISION_MARGIN)
        return false;

    double twice_area = 0.0;
    for (int edge = 0; edge < 4; ++edge)
    {
        if (!raw.corners[edge].allFinite() || edgeLength(raw.corners, edge) < TAG_MIN_EDGE_PX)
            return false;
        const Eigen::Vector2d &a = raw.corners[edge];
        const Eigen::Vector2d &b = raw.corners[(edge + 1) % 4];
        twice_area += a.x() * b.y() - a.y() * b.x();
    }
    if (std::abs(twice_area) < TAG_MIN_EDGE_PX * TAG_MIN_EDGE_PX)
        return false;

    const camodocal::CameraPtr camera = featureTracker->camera(raw.camera_index);
    if (!camera)
        return false;

    observation.id = raw.id;
    observation.camera_index = raw.camera_index;
    observation.timestamp = timestamp;
    observation.hamming = raw.hamming;
    observation.decision_margin = raw.decision_margin;

    for (int corner = 0; corner < 4; ++corner)
    {
        const Eigen::Vector2d pixel = raw.corners[corner];
        if (pixel.x() < 0.0 || pixel.y() < 0.0 || pixel.x() >= camera->imageWidth() ||
            pixel.y() >= camera->imageHeight())
            return false;
        Eigen::Vector3d ray;
        camera->liftSphere(pixel, ray);
        if (!ray.allFinite() || ray.norm() < 1e-9)
            return false;
        ray.normalize();
        if (ray.z() < TAG_MIN_RAY_Z)
            return false;

        observation.pixels[corner] = pixel;
        observation.rays[corner] = ray;
        observation.tangent_bases[corner] = tangentBasis(ray);

        Eigen::Matrix<double, 3, 2> ray_pixel_jacobian;
        for (int axis = 0; axis < 2; ++axis)
        {
            Eigen::Vector2d plus = pixel;
            Eigen::Vector2d minus = pixel;
            plus(axis) += 0.5;
            minus(axis) -= 0.5;
            Eigen::Vector3d ray_plus, ray_minus;
            camera->liftSphere(plus, ray_plus);
            camera->liftSphere(minus, ray_minus);
            ray_pixel_jacobian.col(axis) = ray_plus.normalized() - ray_minus.normalized();
        }

        const double sigma_px = raw.corner_sigma_px[corner] > 0.0
                                    ? raw.corner_sigma_px[corner]
                                    : TAG_DEFAULT_CORNER_SIGMA_PX;
        const Eigen::Matrix2d angular_covariance =
            sigma_px * sigma_px * observation.tangent_bases[corner] * ray_pixel_jacobian *
            ray_pixel_jacobian.transpose() * observation.tangent_bases[corner].transpose() +
            1e-12 * Eigen::Matrix2d::Identity();
        const Eigen::LLT<Eigen::Matrix2d> llt(angular_covariance);
        if (llt.info() != Eigen::Success)
            return false;
        observation.sqrt_information[corner] =
            llt.matrixL().solve(Eigen::Matrix2d::Identity());
    }
    return true;
}

std::vector<TagObservation, Eigen::aligned_allocator<TagObservation>>
Estimator::takeTagObservations(double timestamp)
{
    std::vector<RawTagDetectionFrame> selected;
    {
        std::lock_guard<std::mutex> lock(mBuf);
        while (!tagDetectionBuf.empty() &&
               tagDetectionBuf.front().timestamp < timestamp - TAG_SYNC_TOLERANCE)
            tagDetectionBuf.pop_front();

        for (auto it = tagDetectionBuf.begin(); it != tagDetectionBuf.end();)
        {
            const double delta = std::abs(it->timestamp - timestamp);
            if (delta <= TAG_SYNC_TOLERANCE)
            {
                selected.push_back(*it);
                it = tagDetectionBuf.erase(it);
                continue;
            }
            if (it->timestamp > timestamp + TAG_SYNC_TOLERANCE)
                break;
            ++it;
        }
    }

    std::vector<TagObservation, Eigen::aligned_allocator<TagObservation>> result;
    if (selected.empty())
        return result;

    std::map<std::pair<int, int>, size_t> best_by_id_camera;
    for (const RawTagDetectionFrame &frame : selected)
    {
        for (const RawTagDetection &raw : frame.detections)
        {
            TagObservation observation;
            if (!convertTagDetection(raw, timestamp, observation))
                continue;
            const std::pair<int, int> key(observation.id, observation.camera_index);
            auto existing = best_by_id_camera.find(key);
            if (existing == best_by_id_camera.end())
            {
                best_by_id_camera[key] = result.size();
                result.push_back(observation);
            }
            else if (observation.decision_margin > result[existing->second].decision_margin)
            {
                result[existing->second] = observation;
            }
        }
    }

    for (const TagObservation &observation : result)
    {
        TagState *tag = tag_map.find(observation.id);
        if (tag)
        {
            ++tag->observation_count;
            tag->last_seen = timestamp;
        }
    }
    return result;
}

std::vector<TagPosePriorMeasurement, Eigen::aligned_allocator<TagPosePriorMeasurement>>
Estimator::takeTagPosePriors(double timestamp)
{
    std::vector<TagPosePriorMeasurement, Eigen::aligned_allocator<TagPosePriorMeasurement>> result;
    if (!TAG_POSE_PRIOR_ENABLE)
        return result;

    std::lock_guard<std::mutex> lock(mBuf);
    const bool use_buffer_temporal_hard_reject =
        TAG_POSE_PRIOR_CONFIDENCE_ENABLE &&
        TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE &&
        TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE &&
        TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_ENABLE &&
        TAG_POSE_PRIOR_TEMPORAL_MODEL == "linear";
    const double interpolation_support =
        std::max(TAG_POSE_PRIOR_SYNC_TOLERANCE,
                 TAG_POSE_PRIOR_INTERPOLATION_MAX_SUPPORT);
    const double stale_horizon =
        std::max(TAG_POSE_PRIOR_INTERPOLATE_ENABLE ? interpolation_support
                                                   : TAG_POSE_PRIOR_SYNC_TOLERANCE,
                 use_buffer_temporal_hard_reject
                     ? TAG_POSE_PRIOR_TEMPORAL_WINDOW
                     : TAG_POSE_PRIOR_SYNC_TOLERANCE);
    auto buffer_temporal_keep =
        [&](std::deque<TagPosePriorMeasurement>::iterator measurement) {
            if (!use_buffer_temporal_hard_reject)
                return true;
            const double residual =
                tagPosePriorBufferTemporalResidual(measurement, tagPosePriorBuf);
            if (!std::isfinite(residual))
                return true;
            const bool keep =
                residual <= TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_THRESHOLD;
            if (!keep)
            {
                ROS_INFO_THROTTLE(
                    1.0,
                    "Reject tag pose prior before sliding window: stamp=%.6f temporal_residual=%.4fm threshold=%.4fm",
                    measurement->timestamp, residual,
                    TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_THRESHOLD);
            }
            return keep;
        };

    if (TAG_POSE_PRIOR_INTERPOLATE_ENABLE)
    {
        while (tagPosePriorBuf.size() >= 2 &&
               tagPosePriorBuf[1].timestamp <
                   timestamp - stale_horizon)
            tagPosePriorBuf.pop_front();

        if (tagPosePriorBuf.empty())
            return result;

        auto right = std::lower_bound(
            tagPosePriorBuf.begin(), tagPosePriorBuf.end(), timestamp,
            [](const TagPosePriorMeasurement &measurement, double value) {
                return measurement.timestamp < value;
            });

        auto push_with_frame_time = [&](const TagPosePriorMeasurement &source) {
            TagPosePriorMeasurement measurement = source;
            measurement.timestamp = timestamp;
            result.push_back(measurement);
        };

        if (right != tagPosePriorBuf.end() &&
            std::abs(right->timestamp - timestamp) <= 1e-9)
        {
            if (buffer_temporal_keep(right))
                push_with_frame_time(*right);
            return result;
        }

        const bool has_left = right != tagPosePriorBuf.begin();
        const bool has_right = right != tagPosePriorBuf.end();
        if (has_left && has_right)
        {
            auto left = right;
            --left;
            const double support =
                std::max(std::abs(timestamp - left->timestamp),
                         std::abs(right->timestamp - timestamp));
            const double dt = right->timestamp - left->timestamp;
            if (support <= interpolation_support && dt > 1e-9)
            {
                const double alpha = (timestamp - left->timestamp) / dt;
                TagPosePriorMeasurement measurement = *left;
                measurement.timestamp = timestamp;
                measurement.arrival_time =
                    (1.0 - alpha) * left->arrival_time +
                    alpha * right->arrival_time;
                measurement.position =
                    (1.0 - alpha) * left->position + alpha * right->position;
                measurement.orientation =
                    left->orientation.slerp(alpha, right->orientation).normalized();
                measurement.position_sigma =
                    left->position_sigma.cwiseMax(right->position_sigma);
                measurement.rotation_sigma =
                    left->rotation_sigma.cwiseMax(right->rotation_sigma);
                const double support_scale =
                    std::max(1.0, support / TAG_POSE_PRIOR_SYNC_TOLERANCE);
                measurement.position_sigma *= support_scale;
                measurement.rotation_sigma *= support_scale;
                measurement.valid =
                    measurement.position.allFinite() &&
                    measurement.orientation.coeffs().allFinite() &&
                    measurement.position_sigma.allFinite() &&
                    measurement.rotation_sigma.allFinite();
                if (measurement.valid)
                    result.push_back(measurement);
                return result;
            }
        }

        if (has_right &&
            std::abs(right->timestamp - timestamp) <=
                TAG_POSE_PRIOR_SYNC_TOLERANCE)
        {
            push_with_frame_time(*right);
            return result;
        }
        if (has_left)
        {
            auto left = right;
            --left;
            if (std::abs(left->timestamp - timestamp) <=
                TAG_POSE_PRIOR_SYNC_TOLERANCE)
                push_with_frame_time(*left);
        }
        return result;
    }

    while (!tagPosePriorBuf.empty() &&
           tagPosePriorBuf.front().timestamp < timestamp - stale_horizon)
        tagPosePriorBuf.pop_front();

    for (auto it = tagPosePriorBuf.begin(); it != tagPosePriorBuf.end();)
    {
        const double delta = std::abs(it->timestamp - timestamp);
        if (delta <= TAG_POSE_PRIOR_SYNC_TOLERANCE)
        {
            if (buffer_temporal_keep(it))
                result.push_back(*it);
            it = tagPosePriorBuf.erase(it);
            continue;
        }
        if (it->timestamp > timestamp + TAG_POSE_PRIOR_SYNC_TOLERANCE)
            break;
        ++it;
    }
    return result;
}

bool Estimator::tryInitializeMapAlignmentFromPosePriors()
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE || map_alignment_initialized)
        return map_alignment_initialized;

    struct PosePriorPair
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        int frame = -1;
        double timestamp = 0.0;
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    };

    std::vector<PosePriorPair, Eigen::aligned_allocator<PosePriorPair>> pose_prior_pairs;
    for (int frame = 0; frame <= frame_count; ++frame)
    {
        for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
        {
            if (!measurement.valid)
                continue;
            PosePriorPair pair;
            pair.frame = frame;
            pair.timestamp = measurement.timestamp;
            pair.position = tagPosePriorBodyPosition(measurement);
            pair.orientation = measurement.orientation.normalized();
            pose_prior_pairs.push_back(pair);
        }
    }

    if (pose_prior_pairs.empty())
        return false;

    const int min_pose_priors = TAG_FIX_MAP_ALIGNMENT_AFTER_INIT ? 3 : 1;
    if (static_cast<int>(pose_prior_pairs.size()) < min_pose_priors)
    {
        ROS_INFO_THROTTLE(2.0,
                          "Waiting for tag pose prior map-vio initialization: priors=%zu min=%d",
                          pose_prior_pairs.size(), min_pose_priors);
        return false;
    }

    const int min_position_only_pairs =
        std::max(3, TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_MIN_PAIRS);
    if (TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_ENABLE &&
        static_cast<int>(pose_prior_pairs.size()) < min_position_only_pairs)
    {
        ROS_INFO_THROTTLE(2.0,
                          "Waiting for position-only tag pose prior map-vio initialization: "
                          "priors=%zu min=%d",
                          pose_prior_pairs.size(), min_position_only_pairs);
        return false;
    }

    if (!TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_ENABLE && pose_prior_pairs.size() == 1)
    {
        const PosePriorPair &pair = pose_prior_pairs.front();
        map_R_vio = pair.orientation.toRotationMatrix() * Rs[pair.frame].transpose();
        map_t_vio = pair.position - map_R_vio * Ps[pair.frame];
        poseToArray(map_t_vio, map_R_vio, para_MapToVio);
        map_alignment_initialized = true;
        ROS_INFO("Initialized map-vio alignment from single tag pose prior at %.6f frame=%d",
                 pair.timestamp, pair.frame);
        return true;
    }

    struct PosePriorAlignmentCandidate
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        int frame = -1;
        double timestamp = 0.0;
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d t = Eigen::Vector3d::Zero();
        int inlier_count = 0;
        double median_translation = std::numeric_limits<double>::infinity();
        double p90_translation = std::numeric_limits<double>::infinity();
        double median_rotation = std::numeric_limits<double>::infinity();
        double p90_rotation = std::numeric_limits<double>::infinity();
    };

    auto percentile = [](std::vector<double> values, double ratio) {
        if (values.empty())
            return std::numeric_limits<double>::infinity();
        std::sort(values.begin(), values.end());
        const size_t index = static_cast<size_t>(
            std::floor(std::max(0.0, std::min(1.0, ratio)) *
                       static_cast<double>(values.size() - 1)));
        return values[index];
    };

    auto evaluateCandidate = [&](PosePriorAlignmentCandidate &candidate) {
        std::vector<double> translation_errors;
        std::vector<double> rotation_errors;
        translation_errors.reserve(pose_prior_pairs.size());
        rotation_errors.reserve(pose_prior_pairs.size());
        int inlier_count = 0;
        for (const PosePriorPair &pair : pose_prior_pairs)
        {
            const Eigen::Vector3d predicted_position =
                candidate.t + candidate.R * Ps[pair.frame];
            const Eigen::Quaterniond predicted_orientation(candidate.R * Rs[pair.frame]);
            const double translation_error =
                (predicted_position - pair.position).norm();
            const double rotation_error =
                quaternionLog(pair.orientation.conjugate() * predicted_orientation).norm();
            if (!std::isfinite(translation_error) || !std::isfinite(rotation_error))
                continue;
            translation_errors.push_back(translation_error);
            rotation_errors.push_back(rotation_error);
            if (translation_error <= TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR &&
                rotation_error <= TAG_POSE_PRIOR_MAX_ROTATION_ERROR)
                ++inlier_count;
        }
        if (translation_errors.empty())
            return false;
        candidate.inlier_count = inlier_count;
        candidate.median_translation = percentile(translation_errors, 0.50);
        candidate.p90_translation = percentile(translation_errors, 0.90);
        candidate.median_rotation = percentile(rotation_errors, 0.50);
        candidate.p90_rotation = percentile(rotation_errors, 0.90);
        return true;
    };

    auto estimatePositionOnlyCandidate =
        [&](const std::vector<const PosePriorPair *> &inliers,
            PosePriorAlignmentCandidate &candidate) {
            if (static_cast<int>(inliers.size()) < min_position_only_pairs)
                return false;

            Eigen::Vector3d vio_centroid = Eigen::Vector3d::Zero();
            Eigen::Vector3d map_centroid = Eigen::Vector3d::Zero();
            for (const PosePriorPair *pair : inliers)
            {
                vio_centroid += Ps[pair->frame];
                map_centroid += pair->position;
            }
            vio_centroid /= static_cast<double>(inliers.size());
            map_centroid /= static_cast<double>(inliers.size());

            Eigen::Matrix3d cross_covariance = Eigen::Matrix3d::Zero();
            for (const PosePriorPair *pair : inliers)
            {
                cross_covariance +=
                    (Ps[pair->frame] - vio_centroid) *
                    (pair->position - map_centroid).transpose();
            }

            Eigen::JacobiSVD<Eigen::Matrix3d> svd(
                cross_covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
            if (svd.matrixU().hasNaN() || svd.matrixV().hasNaN())
                return false;

            Eigen::Matrix3d reflection_fix = Eigen::Matrix3d::Identity();
            if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0.0)
                reflection_fix(2, 2) = -1.0;

            candidate.R = svd.matrixV() * reflection_fix * svd.matrixU().transpose();
            candidate.t = map_centroid - candidate.R * vio_centroid;
            return candidate.R.allFinite() && candidate.t.allFinite();
        };

    auto evaluatePositionOnlyCandidate =
        [&](PosePriorAlignmentCandidate &candidate,
            std::vector<const PosePriorPair *> *accepted_pairs) {
            std::vector<double> translation_errors;
            std::vector<double> rotation_errors;
            translation_errors.reserve(pose_prior_pairs.size());
            rotation_errors.reserve(pose_prior_pairs.size());
            int inlier_count = 0;
            if (accepted_pairs)
                accepted_pairs->clear();
            for (const PosePriorPair &pair : pose_prior_pairs)
            {
                const Eigen::Vector3d predicted_position =
                    candidate.t + candidate.R * Ps[pair.frame];
                const Eigen::Quaterniond predicted_orientation(candidate.R * Rs[pair.frame]);
                const double translation_error =
                    (predicted_position - pair.position).norm();
                const double rotation_error =
                    quaternionLog(pair.orientation.conjugate() * predicted_orientation).norm();
                if (!std::isfinite(translation_error) || !std::isfinite(rotation_error))
                    continue;
                translation_errors.push_back(translation_error);
                rotation_errors.push_back(rotation_error);
                if (translation_error <= TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_MAX_PAIR_ERROR)
                {
                    ++inlier_count;
                    if (accepted_pairs)
                        accepted_pairs->push_back(&pair);
                }
            }
            if (translation_errors.empty())
                return false;
            candidate.inlier_count = inlier_count;
            candidate.median_translation = percentile(translation_errors, 0.50);
            candidate.p90_translation = percentile(translation_errors, 0.90);
            candidate.median_rotation = percentile(rotation_errors, 0.50);
            candidate.p90_rotation = percentile(rotation_errors, 0.90);
            return true;
        };

    if (TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_ENABLE)
    {
        PosePriorAlignmentCandidate position_candidate;
        position_candidate.frame = pose_prior_pairs.back().frame;
        position_candidate.timestamp = pose_prior_pairs.back().timestamp;

        std::vector<const PosePriorPair *> active_pairs;
        active_pairs.reserve(pose_prior_pairs.size());
        for (const PosePriorPair &pair : pose_prior_pairs)
            active_pairs.push_back(&pair);

        bool has_position_candidate = false;
        std::vector<const PosePriorPair *> accepted_pairs;
        for (int iteration = 0; iteration < 4; ++iteration)
        {
            PosePriorAlignmentCandidate candidate;
            candidate.frame = position_candidate.frame;
            candidate.timestamp = position_candidate.timestamp;
            if (!estimatePositionOnlyCandidate(active_pairs, candidate) ||
                !evaluatePositionOnlyCandidate(candidate, &accepted_pairs) ||
                candidate.inlier_count < min_position_only_pairs)
                break;

            position_candidate = candidate;
            has_position_candidate = true;
            if (accepted_pairs.size() == active_pairs.size())
                break;
            active_pairs = accepted_pairs;
        }

        if (!has_position_candidate)
        {
            ROS_INFO_THROTTLE(2.0,
                              "Waiting for position-only tag pose prior map-vio initialization: "
                              "priors=%zu min_inliers=%d gate=%.3fm",
                              pose_prior_pairs.size(), min_position_only_pairs,
                              TAG_POSE_PRIOR_ALIGNMENT_POSITION_ONLY_MAX_PAIR_ERROR);
            return false;
        }

        map_R_vio = position_candidate.R;
        map_t_vio = position_candidate.t;
        poseToArray(map_t_vio, map_R_vio, para_MapToVio);
        map_alignment_initialized = true;
        ROS_INFO("Position-only initialized map-vio alignment from tag pose priors at %.6f "
                 "frame=%d inliers=%d/%zu median=%.3fm p90=%.3fm "
                 "orientation_check_median=%.3fdeg orientation_check_p90=%.3fdeg",
                 position_candidate.timestamp, position_candidate.frame,
                 position_candidate.inlier_count, pose_prior_pairs.size(),
                 position_candidate.median_translation,
                 position_candidate.p90_translation,
                 position_candidate.median_rotation * 180.0 / M_PI,
                 position_candidate.p90_rotation * 180.0 / M_PI);
        return true;
    }

    PosePriorAlignmentCandidate best_candidate;
    bool has_best = false;
    for (const PosePriorPair &pair : pose_prior_pairs)
    {
        PosePriorAlignmentCandidate candidate;
        candidate.frame = pair.frame;
        candidate.timestamp = pair.timestamp;
        candidate.R = pair.orientation.toRotationMatrix() * Rs[pair.frame].transpose();
        candidate.t = pair.position - candidate.R * Ps[pair.frame];
        if (!evaluateCandidate(candidate) ||
            candidate.inlier_count < min_pose_priors)
            continue;

        if (!has_best ||
            candidate.inlier_count > best_candidate.inlier_count ||
            (candidate.inlier_count == best_candidate.inlier_count &&
             candidate.median_translation < best_candidate.median_translation) ||
            (candidate.inlier_count == best_candidate.inlier_count &&
             candidate.median_translation == best_candidate.median_translation &&
             candidate.median_rotation < best_candidate.median_rotation))
        {
            best_candidate = candidate;
            has_best = true;
        }
    }

    if (!has_best)
    {
        ROS_INFO_THROTTLE(2.0,
                          "Waiting for robust tag pose prior map-vio initialization: "
                          "priors=%zu min_inliers=%d gate=%.3fm/%.3fdeg",
                          pose_prior_pairs.size(), min_pose_priors,
                          TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR,
                          TAG_POSE_PRIOR_MAX_ROTATION_ERROR * 180.0 / M_PI);
        return false;
    }

    map_R_vio = best_candidate.R;
    map_t_vio = best_candidate.t;
    poseToArray(map_t_vio, map_R_vio, para_MapToVio);
    map_alignment_initialized = true;
    ROS_INFO("Robust initialized map-vio alignment from tag pose priors at %.6f frame=%d "
             "inliers=%d/%zu median=%.3fm/%.3fdeg p90=%.3fm/%.3fdeg",
             best_candidate.timestamp, best_candidate.frame,
             best_candidate.inlier_count, pose_prior_pairs.size(),
             best_candidate.median_translation,
             best_candidate.median_rotation * 180.0 / M_PI,
             best_candidate.p90_translation,
             best_candidate.p90_rotation * 180.0 / M_PI);
    return true;
}

bool Estimator::tryInitializeMapAlignment()
{
    if (!ENABLE_TAGS || map_alignment_initialized)
        return map_alignment_initialized;

    struct AlignmentCandidate
    {
        int frame = -1;
        int tag_id = -1;
        int camera_index = -1;
        double timestamp = 0.0;
        double init_rms = std::numeric_limits<double>::infinity();
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d t = Eigen::Vector3d::Zero();
        int residual_count = 0;
        int distinct_tag_count = 0;
        double median_rms = std::numeric_limits<double>::infinity();
        double p90_rms = std::numeric_limits<double>::infinity();
    };

    auto evaluateCandidate = [&](AlignmentCandidate &candidate) {
        std::vector<double> residuals;
        std::set<int> tag_ids;
        double candidate_map_pose[7];
        poseToArray(candidate.t, candidate.R, candidate_map_pose);

        for (int eval_frame = 0; eval_frame <= frame_count; ++eval_frame)
        {
            poseToArray(Ps[eval_frame], Rs[eval_frame], para_Pose[eval_frame]);
            for (const TagObservation &eval_observation : tag_observations[eval_frame])
            {
                TagState *eval_tag = tag_map.find(eval_observation.id);
                if (!eval_tag)
                    continue;
                const int camera_index = eval_observation.camera_index;
                if (camera_index < 0 || camera_index >= NUM_OF_CAM)
                    continue;

                eval_tag->stateToParameters();
                poseToArray(tic[camera_index], ric[camera_index],
                            para_Ex_Pose[camera_index]);
                TagProjectionFactor factor(eval_observation, eval_tag->size);
                const double *blocks[] = {para_Pose[eval_frame],
                                          para_Ex_Pose[camera_index],
                                          candidate_map_pose,
                                          eval_tag->parameters.data()};
                const double rms = factor.angularResidualRms(blocks);
                if (!std::isfinite(rms))
                    continue;
                residuals.push_back(rms);
                tag_ids.insert(eval_observation.id);
            }
        }

        if (residuals.empty())
            return false;
        std::sort(residuals.begin(), residuals.end());
        candidate.residual_count = static_cast<int>(residuals.size());
        candidate.distinct_tag_count = static_cast<int>(tag_ids.size());
        candidate.median_rms = residuals[residuals.size() / 2];
        candidate.p90_rms =
            residuals[static_cast<size_t>(std::floor(0.90 * (residuals.size() - 1)))];
        return true;
    };

    const double single_init_gate =
        TAG_ALIGNMENT_INIT_GATE > 0.0 ? TAG_ALIGNMENT_INIT_GATE
                                      : std::max(TAG_OUTLIER_ANGLE * 3.0, 0.10);

    std::vector<AlignmentCandidate> candidates;
    for (int frame = 0; frame <= frame_count; ++frame)
    {
        for (const TagObservation &observation : tag_observations[frame])
        {
            TagState *tag = tag_map.find(observation.id);
            if (!tag)
                continue;

            std::vector<cv::Point3f> object_points;
            std::vector<cv::Point2f> image_points;
            const double h = tag->size * 0.5;
            const Eigen::Vector3d tag_corners[4] = {
                {-h, h, 0.0}, {h, h, 0.0}, {h, -h, 0.0}, {-h, -h, 0.0}};
            bool perspective_valid = true;
            for (int corner = 0; corner < 4; ++corner)
            {
                const Eigen::Vector3d p_m = tag->orientation * tag_corners[corner] + tag->position;
                object_points.emplace_back(p_m.x(), p_m.y(), p_m.z());
                const Eigen::Vector3d &ray = observation.rays[corner];
                if (ray.z() < 0.15)
                {
                    perspective_valid = false;
                    break;
                }
                image_points.emplace_back(ray.x() / ray.z(), ray.y() / ray.z());
            }
            if (!perspective_valid)
                continue;

            cv::Mat rvec, tvec;
            const cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
            if (!cv::solvePnP(object_points, image_points, K, cv::Mat(), rvec, tvec, false,
                              cv::SOLVEPNP_ITERATIVE))
                continue;

            cv::Mat cv_R_cm;
            cv::Rodrigues(rvec, cv_R_cm);
            Eigen::Matrix3d R_cm;
            Eigen::Vector3d p_cm;
            cv::cv2eigen(cv_R_cm, R_cm);
            cv::cv2eigen(tvec, p_cm);
            const Eigen::Matrix3d R_mc = R_cm.transpose();
            const Eigen::Vector3d p_mc = -R_mc * p_cm;

            const int camera_index = observation.camera_index;
            const Eigen::Matrix3d R_cb = ric[camera_index].transpose();
            const Eigen::Vector3d p_cb = -R_cb * tic[camera_index];
            const Eigen::Matrix3d R_mb = R_mc * R_cb;
            const Eigen::Vector3d p_mb = p_mc + R_mc * p_cb;

            const Eigen::Matrix3d candidate_map_R_vio = R_mb * Rs[frame].transpose();
            const Eigen::Vector3d candidate_map_t_vio =
                p_mb - candidate_map_R_vio * Ps[frame];
            double candidate_map_pose[7];
            poseToArray(candidate_map_t_vio, candidate_map_R_vio, candidate_map_pose);

            tag->stateToParameters();
            poseToArray(Ps[frame], Rs[frame], para_Pose[frame]);
            poseToArray(tic[camera_index], ric[camera_index], para_Ex_Pose[camera_index]);
            TagProjectionFactor factor(observation, tag->size);
            const double *blocks[] = {para_Pose[frame], para_Ex_Pose[camera_index],
                                      candidate_map_pose, tag->parameters.data()};
            const double init_rms = factor.angularResidualRms(blocks);
            if (init_rms > single_init_gate)
                continue;

            if (!TAG_ALIGNMENT_ROBUST_INIT)
            {
                map_R_vio = candidate_map_R_vio;
                map_t_vio = candidate_map_t_vio;
                poseToArray(map_t_vio, map_R_vio, para_MapToVio);
                map_alignment_initialized = true;
                ROS_INFO("Initialized map-vio alignment from tag %d at %.6f init_rms=%.3fdeg",
                         tag->id, observation.timestamp, init_rms * 180.0 / M_PI);
                return true;
            }

            AlignmentCandidate candidate;
            candidate.frame = frame;
            candidate.tag_id = tag->id;
            candidate.camera_index = camera_index;
            candidate.timestamp = observation.timestamp;
            candidate.init_rms = init_rms;
            candidate.R = candidate_map_R_vio;
            candidate.t = candidate_map_t_vio;
            if (evaluateCandidate(candidate))
                candidates.push_back(candidate);
        }
    }

    const int min_residuals = std::max(1, TAG_ALIGNMENT_MIN_RESIDUALS);
    const int min_distinct_tags = std::max(1, TAG_ALIGNMENT_MIN_TAGS);
    const double median_gate = TAG_ALIGNMENT_MEDIAN_GATE;
    const double p90_gate = TAG_ALIGNMENT_P90_GATE;
    AlignmentCandidate best_candidate;
    bool has_best = false;
    for (const AlignmentCandidate &candidate : candidates)
    {
        if (candidate.residual_count < min_residuals ||
            candidate.distinct_tag_count < min_distinct_tags ||
            candidate.median_rms > median_gate || candidate.p90_rms > p90_gate)
            continue;
        if (!has_best || candidate.median_rms < best_candidate.median_rms ||
            (candidate.median_rms == best_candidate.median_rms &&
             candidate.p90_rms < best_candidate.p90_rms))
        {
            best_candidate = candidate;
            has_best = true;
        }
    }

    if (!has_best)
    {
        ROS_INFO_THROTTLE(2.0,
                          "Waiting for robust map-vio alignment candidates: candidates=%zu "
                          "min_residuals=%d min_tags=%d median_gate=%.3fdeg p90_gate=%.3fdeg",
                          candidates.size(), min_residuals, min_distinct_tags,
                          median_gate * 180.0 / M_PI, p90_gate * 180.0 / M_PI);
        return false;
    }

    map_R_vio = best_candidate.R;
    map_t_vio = best_candidate.t;
    poseToArray(map_t_vio, map_R_vio, para_MapToVio);
    map_alignment_initialized = true;
    ROS_INFO("Robust initialized map-vio alignment from tag %d at %.6f "
             "init_rms=%.3fdeg median=%.3fdeg p90=%.3fdeg n=%d ids=%d",
             best_candidate.tag_id, best_candidate.timestamp,
             best_candidate.init_rms * 180.0 / M_PI,
             best_candidate.median_rms * 180.0 / M_PI,
             best_candidate.p90_rms * 180.0 / M_PI,
             best_candidate.residual_count, best_candidate.distinct_tag_count);
    return true;
}

bool Estimator::initializeTagFromObservation(TagState &tag, const TagObservation &observation,
                                             int frame)
{
    const double h = tag.size * 0.5;
    const Eigen::Vector3d tag_corners[4] = {
        {-h, h, 0.0}, {h, h, 0.0}, {h, -h, 0.0}, {-h, -h, 0.0}};
    std::vector<cv::Point3f> object_points;
    std::vector<cv::Point2f> image_points;
    object_points.reserve(4);
    image_points.reserve(4);
    for (int corner = 0; corner < 4; ++corner)
    {
        const Eigen::Vector3d &ray = observation.rays[corner];
        if (ray.z() < 0.05)
            return false;
        object_points.emplace_back(tag_corners[corner].x(), tag_corners[corner].y(), 0.0);
        image_points.emplace_back(ray.x() / ray.z(), ray.y() / ray.z());
    }

    std::vector<cv::Mat> rotation_vectors;
    std::vector<cv::Mat> translation_vectors;
    const int solution_count = cv::solvePnPGeneric(
        object_points, image_points, cv::Mat::eye(3, 3, CV_64F), cv::Mat(),
        rotation_vectors, translation_vectors, false, cv::SOLVEPNP_IPPE_SQUARE);
    if (solution_count <= 0)
        return false;

    const int camera = observation.camera_index;
    const Eigen::Matrix3d R_mc = map_R_vio * Rs[frame] * ric[camera];
    const Eigen::Vector3d p_mc = map_R_vio * (Ps[frame] + Rs[frame] * tic[camera]) + map_t_vio;
    double best_score = std::numeric_limits<double>::infinity();
    Eigen::Vector3d best_position = tag.position;
    Eigen::Quaterniond best_orientation = tag.orientation;

    for (int solution = 0; solution < solution_count; ++solution)
    {
        cv::Mat cv_R_ct;
        cv::Rodrigues(rotation_vectors[solution], cv_R_ct);
        Eigen::Matrix3d R_ct;
        Eigen::Vector3d p_ct;
        cv::cv2eigen(cv_R_ct, R_ct);
        cv::cv2eigen(translation_vectors[solution], p_ct);
        if (!R_ct.allFinite() || !p_ct.allFinite())
            continue;

        double angular_error_squared = 0.0;
        bool cheirality_valid = true;
        for (int corner = 0; corner < 4; ++corner)
        {
            const Eigen::Vector3d p_c = R_ct * tag_corners[corner] + p_ct;
            if (p_c.z() <= 1e-4)
            {
                cheirality_valid = false;
                break;
            }
            const double cosine = std::max(-1.0, std::min(1.0,
                p_c.normalized().dot(observation.rays[corner])));
            const double angle = std::acos(cosine);
            angular_error_squared += angle * angle;
        }
        if (!cheirality_valid)
            continue;

        const Eigen::Vector3d candidate_position = p_mc + R_mc * p_ct;
        Eigen::Quaterniond candidate_orientation(R_mc * R_ct);
        candidate_orientation.normalize();
        Eigen::Quaterniond prior_delta = tag.prior_orientation.conjugate() * candidate_orientation;
        if (prior_delta.w() < 0.0)
            prior_delta.coeffs() *= -1.0;
        const Eigen::AngleAxisd prior_rotation(prior_delta);
        const Eigen::Vector3d rotation_error = prior_rotation.angle() * prior_rotation.axis();
        const double prior_score =
            ((candidate_position - tag.prior_position).cwiseQuotient(tag.position_sigma)).squaredNorm() +
            rotation_error.cwiseQuotient(tag.rotation_sigma).squaredNorm();
        const double half_degree = 0.5 * M_PI / 180.0;
        const double score = angular_error_squared / (4.0 * half_degree * half_degree) +
                             0.01 * prior_score;
        if (score < best_score)
        {
            best_score = score;
            best_position = candidate_position;
            best_orientation = candidate_orientation;
        }
    }

    if (!std::isfinite(best_score))
        return false;
    tag.position = best_position;
    tag.orientation = best_orientation;
    tag.stateToParameters();
    tag.initialized_from_observation = true;
    ROS_INFO("Initialized refinable tag %d from camera %d observation at %.6f",
             tag.id, observation.camera_index, observation.timestamp);
    return true;
}

void Estimator::initializeUnseenTagStates()
{
    if (!ENABLE_TAGS || !TAG_REFINE_MAP || !map_alignment_initialized)
        return;
    for (int frame = 0; frame <= frame_count; ++frame)
    {
        for (const TagObservation &observation : tag_observations[frame])
        {
            TagState *tag = tag_map.find(observation.id);
            if (tag && !tag->fixed && !tag->initialized_from_observation)
                initializeTagFromObservation(*tag, observation, frame);
        }
    }
}

ceres::CostFunction *Estimator::createTagProjectionCost(const TagObservation &observation,
                                                        const TagState &tag) const
{
    if (TAG_FACTOR_MODE == "center")
        return new TagCenterProjectionFactor(observation, TAG_CENTER_SIGMA);
    return new TagProjectionFactor(observation, tag.size);
}

double Estimator::tagObservationResidualRms(const TagObservation &observation,
                                            const TagState &tag,
                                            const double *const *parameters) const
{
    if (TAG_FACTOR_MODE == "center")
    {
        TagCenterProjectionFactor factor(observation, TAG_CENTER_SIGMA);
        return factor.angularResidualRms(parameters);
    }
    TagProjectionFactor factor(observation, tag.size);
    return factor.angularResidualRms(parameters);
}

void Estimator::addTagFactors(ceres::Problem &problem, ceres::LossFunction *loss_function,
                              int max_frame)
{
    if (!ENABLE_TAGS || !map_alignment_initialized)
        return;

    int factor_count = 0;
    int invalid_count = 0;
    int missing_tag_count = 0;
    int outlier_count = 0;
    for (int frame = 0; frame <= max_frame; ++frame)
    {
        for (const TagObservation &observation : tag_observations[frame])
        {
            if (!observation.valid)
            {
                ++invalid_count;
                continue;
            }
            TagState *tag = tag_map.find(observation.id);
            if (!tag)
            {
                ++missing_tag_count;
                continue;
            }

            const double *blocks[] = {para_Pose[frame], para_Ex_Pose[observation.camera_index],
                                      para_MapToVio, tag->parameters.data()};
            if (tag->observation_count > 1 &&
                tagObservationResidualRms(observation, *tag, blocks) > TAG_OUTLIER_ANGLE)
            {
                ++outlier_count;
                continue;
            }
            ceres::CostFunction *factor = createTagProjectionCost(observation, *tag);
            problem.AddResidualBlock(factor, loss_function, para_Pose[frame],
                                     para_Ex_Pose[observation.camera_index], para_MapToVio,
                                     tag->parameters.data());
            ++factor_count;
        }
    }
    ROS_INFO_THROTTLE(2.0,
                      "Tag factors: added=%d outlier_skipped=%d invalid_skipped=%d "
                      "missing_tag_skipped=%d gate=%.3fdeg",
                      factor_count, outlier_count, invalid_count, missing_tag_count,
                      TAG_OUTLIER_ANGLE * 180.0 / M_PI);
}

bool Estimator::computeTagPosePriorResiduals(int frame,
                                             const TagPosePriorMeasurement &measurement,
                                             double &translation_error,
                                             double &rotation_error) const
{
    if (frame < 0 || frame > WINDOW_SIZE || !measurement.valid ||
        !measurement.position.allFinite() || !measurement.position_sigma.allFinite() ||
        !measurement.rotation_sigma.allFinite())
        return false;

    Eigen::Quaterniond measurement_orientation = measurement.orientation;
    measurement_orientation.normalize();
    if (!std::isfinite(measurement_orientation.w()) ||
        !measurement_orientation.vec().allFinite())
        return false;

    const Eigen::Vector3d predicted_body_position =
        map_t_vio + map_R_vio * Ps[frame];
    const Eigen::Quaterniond predicted_orientation(map_R_vio * Rs[frame]);
    const Eigen::Vector3d predicted_position =
        predicted_body_position +
        predicted_orientation * TAG_POSE_PRIOR_BODY_TRANSLATION;
    translation_error = (predicted_position - measurement.position).norm();
    rotation_error =
        quaternionLog(measurement_orientation.conjugate() * predicted_orientation).norm();
    return std::isfinite(translation_error) && std::isfinite(rotation_error);
}

bool Estimator::tagPosePriorPassesGate(int frame, const TagPosePriorMeasurement &measurement,
                                       double &translation_error, double &rotation_error) const
{
    return computeTagPosePriorResiduals(frame, measurement, translation_error,
                                        rotation_error) &&
           translation_error <= TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR &&
           rotation_error <= TAG_POSE_PRIOR_MAX_ROTATION_ERROR;
}

double Estimator::tagPosePriorTemporalResidual(
    int frame, const TagPosePriorMeasurement &measurement) const
{
    if (!TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE ||
        TAG_POSE_PRIOR_TEMPORAL_WINDOW <= 0.0 || frame < 0 || frame > WINDOW_SIZE)
        return std::numeric_limits<double>::quiet_NaN();

    const Eigen::Vector3d measurement_position =
        tagPosePriorBodyPosition(measurement);
    if (TAG_POSE_PRIOR_TEMPORAL_MODEL == "linear")
    {
        bool has_left = false;
        bool has_right = false;
        double left_dt = std::numeric_limits<double>::infinity();
        double right_dt = std::numeric_limits<double>::infinity();
        TagPosePriorMeasurement left;
        TagPosePriorMeasurement right;
        const int max_frame = std::max(0, std::min(frame_count, WINDOW_SIZE));
        for (int candidate_frame = 0; candidate_frame <= max_frame; ++candidate_frame)
        {
            for (const TagPosePriorMeasurement &candidate :
                 tag_pose_priors[candidate_frame])
            {
                if (!candidate.valid || !candidate.position.allFinite() ||
                    !std::isfinite(candidate.timestamp))
                    continue;
                const double dt = candidate.timestamp - measurement.timestamp;
                if (std::abs(dt) <= 1e-9 ||
                    std::abs(dt) > TAG_POSE_PRIOR_TEMPORAL_WINDOW)
                    continue;
                if (dt < 0.0 && -dt < left_dt)
                {
                    left_dt = -dt;
                    left = candidate;
                    has_left = true;
                }
                else if (dt > 0.0 && dt < right_dt)
                {
                    right_dt = dt;
                    right = candidate;
                    has_right = true;
                }
            }
        }
        if (!has_left || !has_right || right.timestamp <= left.timestamp)
            return std::numeric_limits<double>::quiet_NaN();
        const double alpha = (measurement.timestamp - left.timestamp) /
                             (right.timestamp - left.timestamp);
        const Eigen::Vector3d predicted =
            (1.0 - alpha) * tagPosePriorBodyPosition(left) +
            alpha * tagPosePriorBodyPosition(right);
        if (!predicted.allFinite() || !measurement_position.allFinite())
            return std::numeric_limits<double>::quiet_NaN();
        return (measurement_position - predicted).norm();
    }

    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> neighbors;
    const int max_frame = std::max(0, std::min(frame_count, WINDOW_SIZE));
    for (int candidate_frame = 0; candidate_frame <= max_frame; ++candidate_frame)
    {
        for (const TagPosePriorMeasurement &candidate : tag_pose_priors[candidate_frame])
        {
            if (!candidate.valid || !candidate.position.allFinite())
                continue;
            if (std::abs(candidate.timestamp - measurement.timestamp) >
                TAG_POSE_PRIOR_TEMPORAL_WINDOW)
                continue;
            neighbors.push_back(tagPosePriorBodyPosition(candidate));
        }
    }

    if (static_cast<int>(neighbors.size()) < TAG_POSE_PRIOR_TEMPORAL_MIN_SAMPLES)
        return std::numeric_limits<double>::quiet_NaN();

    std::vector<double> xs;
    std::vector<double> ys;
    std::vector<double> zs;
    xs.reserve(neighbors.size());
    ys.reserve(neighbors.size());
    zs.reserve(neighbors.size());
    for (const Eigen::Vector3d &position : neighbors)
    {
        xs.push_back(position.x());
        ys.push_back(position.y());
        zs.push_back(position.z());
    }
    const Eigen::Vector3d median_position(medianScalar(xs), medianScalar(ys),
                                          medianScalar(zs));
    if (!median_position.allFinite())
        return std::numeric_limits<double>::quiet_NaN();
    return (measurement_position - median_position).norm();
}

double Estimator::tagPosePriorBufferTemporalResidual(
    std::deque<TagPosePriorMeasurement>::const_iterator measurement,
    const std::deque<TagPosePriorMeasurement> &buffer) const
{
    if (!TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE ||
        TAG_POSE_PRIOR_TEMPORAL_WINDOW <= 0.0 ||
        measurement == buffer.end() || !measurement->valid ||
        !measurement->position.allFinite() ||
        !std::isfinite(measurement->timestamp))
        return std::numeric_limits<double>::quiet_NaN();

    bool has_left = false;
    bool has_right = false;
    double left_dt = std::numeric_limits<double>::infinity();
    double right_dt = std::numeric_limits<double>::infinity();
    TagPosePriorMeasurement left;
    TagPosePriorMeasurement right;

    for (auto candidate = buffer.begin(); candidate != buffer.end(); ++candidate)
    {
        if (candidate == measurement || !candidate->valid ||
            !candidate->position.allFinite() ||
            !std::isfinite(candidate->timestamp))
            continue;
        const double dt = candidate->timestamp - measurement->timestamp;
        if (std::abs(dt) <= 1e-9 ||
            std::abs(dt) > TAG_POSE_PRIOR_TEMPORAL_WINDOW)
            continue;
        if (dt < 0.0 && -dt < left_dt)
        {
            left_dt = -dt;
            left = *candidate;
            has_left = true;
        }
        else if (dt > 0.0 && dt < right_dt)
        {
            right_dt = dt;
            right = *candidate;
            has_right = true;
        }
    }

    if (!has_left || !has_right || right.timestamp <= left.timestamp)
        return std::numeric_limits<double>::quiet_NaN();

    const double alpha =
        (measurement->timestamp - left.timestamp) / (right.timestamp - left.timestamp);
    if (alpha < 0.0 || alpha > 1.0)
        return std::numeric_limits<double>::quiet_NaN();

    const Eigen::Vector3d predicted =
        (1.0 - alpha) * tagPosePriorBodyPosition(left) +
        alpha * tagPosePriorBodyPosition(right);
    const Eigen::Vector3d observed = tagPosePriorBodyPosition(*measurement);
    if (!predicted.allFinite() || !observed.allFinite())
        return std::numeric_limits<double>::quiet_NaN();
    return (observed - predicted).norm();
}

bool Estimator::prepareTagPosePriorForFactor(
    int frame, const TagPosePriorMeasurement &measurement,
    TagPosePriorMeasurement &adjusted_measurement,
    TagPosePriorConfidenceStats &stats) const
{
    adjusted_measurement = measurement;
    stats = TagPosePriorConfidenceStats();
    stats.vins_healthy =
        solver_flag == NON_LINEAR && map_alignment_initialized &&
        frame_count >= TAG_POSE_PRIOR_VIO_CONSISTENCY_MIN_WINDOW_FRAMES;

    if (!computeTagPosePriorResiduals(frame, measurement,
                                      stats.translation_error,
                                      stats.rotation_error))
    {
        stats.status = "residual_failed";
        return false;
    }

    if (!TAG_POSE_PRIOR_CONFIDENCE_ENABLE)
    {
        const bool keep =
            stats.translation_error <= TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR &&
            stats.rotation_error <= TAG_POSE_PRIOR_MAX_ROTATION_ERROR;
        stats.status = keep ? "accepted" : "hard_gate_reject";
        return keep;
    }

    if ((TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_TRANSLATION > 0.0 &&
         stats.translation_error > TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_TRANSLATION) ||
        (TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_ROTATION > 0.0 &&
         stats.rotation_error > TAG_POSE_PRIOR_CONFIDENCE_HARD_REJECT_ROTATION))
    {
        stats.status = "confidence_hard_reject";
        return false;
    }

    double self_scale = 1.0;
    stats.covariance_scale =
        std::max(maxRelativeSigma(measurement.position_sigma,
                                  TAG_POSE_PRIOR_POSITION_SIGMA),
                 maxRelativeSigma(measurement.rotation_sigma,
                                  TAG_POSE_PRIOR_ROTATION_SIGMA));
    if (TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE &&
        TAG_POSE_PRIOR_COVARIANCE_CONFIDENCE_ENABLE)
    {
        stats.covariance_used = true;
        self_scale = std::max(self_scale, stats.covariance_scale);
    }

    if (TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE &&
        TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE)
    {
        stats.temporal_error = tagPosePriorTemporalResidual(frame, measurement);
        if (std::isfinite(stats.temporal_error))
        {
            stats.temporal_used = true;
            if (TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_ENABLE &&
                stats.temporal_error >
                    TAG_POSE_PRIOR_TEMPORAL_HARD_REJECT_THRESHOLD)
            {
                stats.status = "temporal_hard_reject";
                return false;
            }
            if (stats.temporal_error > TAG_POSE_PRIOR_TEMPORAL_THRESHOLD)
            {
                self_scale = std::max(
                    self_scale,
                    stats.temporal_error / TAG_POSE_PRIOR_TEMPORAL_THRESHOLD);
            }
        }
    }
    stats.tag_self_scale = std::max(1.0, self_scale);
    stats.tag_self_confidence = confidenceFromScale(stats.tag_self_scale);

    double vio_scale = 1.0;
    if (TAG_POSE_PRIOR_SOFT_GATE_ENABLE &&
        TAG_POSE_PRIOR_VIO_CONSISTENCY_ENABLE &&
        stats.vins_healthy)
    {
        const double translation_scale =
            stats.translation_error / TAG_POSE_PRIOR_SOFT_TRANSLATION_THRESHOLD;
        const double rotation_scale =
            stats.rotation_error / TAG_POSE_PRIOR_SOFT_ROTATION_THRESHOLD;
        vio_scale = std::max(1.0, std::max(translation_scale, rotation_scale));
        stats.vio_consistency_used = true;
    }
    stats.vio_consistency_scale = std::max(1.0, vio_scale);
    if (stats.vio_consistency_used)
        stats.vio_consistency_confidence =
            confidenceFromScale(stats.vio_consistency_scale);

    stats.sigma_scale =
        std::max(1.0,
                 std::min(TAG_POSE_PRIOR_MAX_SIGMA_SCALE,
                          std::max(stats.tag_self_scale,
                                   stats.vio_consistency_scale)));
    adjusted_measurement.position_sigma =
        (measurement.position_sigma * stats.sigma_scale).cwiseMax(
            Eigen::Vector3d::Constant(1e-6));
    adjusted_measurement.rotation_sigma =
        (measurement.rotation_sigma * stats.sigma_scale).cwiseMax(
            Eigen::Vector3d::Constant(1e-6));
    const bool valid = adjusted_measurement.position_sigma.allFinite() &&
                       adjusted_measurement.rotation_sigma.allFinite();
    stats.status = valid ? "accepted" : "adjusted_sigma_invalid";
    return valid;
}

void Estimator::trimTagPosePriorFuserHistory(double horizon)
{
    const double keep_window =
        std::max(TAG_POSE_PRIOR_VINS_INFORMED_WINDOW,
                 TAG_POSE_PRIOR_VINS_INFORMED_FIT_WINDOW) + 2.0;
    const double min_timestamp = horizon - keep_window;
    while (!tag_pose_prior_fuser_tags.empty() &&
           tag_pose_prior_fuser_tags.front().timestamp < min_timestamp)
        tag_pose_prior_fuser_tags.pop_front();
    while (!tag_pose_prior_fuser_vins.empty() &&
           tag_pose_prior_fuser_vins.front().timestamp < min_timestamp)
        tag_pose_prior_fuser_vins.pop_front();
}

bool Estimator::tagPosePriorFuserTemporalKeep(
    const TagPosePriorFuserSample &sample) const
{
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> positions;
    positions.reserve(tag_pose_prior_fuser_tags.size() + 1);
    for (const TagPosePriorFuserSample &candidate : tag_pose_prior_fuser_tags)
    {
        if (std::abs(candidate.timestamp - sample.timestamp) <=
            TAG_POSE_PRIOR_VINS_INFORMED_WINDOW)
            positions.push_back(candidate.position);
    }
    positions.push_back(sample.position);

    const int min_samples = std::max(1, TAG_POSE_PRIOR_VINS_INFORMED_MIN_SAMPLES);
    if (static_cast<int>(positions.size()) < min_samples)
        return true;

    std::vector<char> keep(positions.size(), 1);
    const size_t sample_index = positions.size() - 1;
    for (int pass = 0; pass < 2; ++pass)
    {
        std::vector<double> xs;
        std::vector<double> ys;
        std::vector<double> zs;
        xs.reserve(positions.size());
        ys.reserve(positions.size());
        zs.reserve(positions.size());
        for (size_t i = 0; i < positions.size(); ++i)
        {
            if (!keep[i])
                continue;
            xs.push_back(positions[i].x());
            ys.push_back(positions[i].y());
            zs.push_back(positions[i].z());
        }
        if (static_cast<int>(xs.size()) < min_samples)
            break;
        const Eigen::Vector3d median_position(
            medianScalar(xs), medianScalar(ys), medianScalar(zs));
        if (!median_position.allFinite())
            break;
        std::vector<char> next_keep(positions.size(), 0);
        for (size_t i = 0; i < positions.size(); ++i)
        {
            next_keep[i] =
                (positions[i] - median_position).norm() <=
                TAG_POSE_PRIOR_VINS_INFORMED_POSITION_THRESHOLD;
        }
        keep.swap(next_keep);
    }
    return keep[sample_index] != 0;
}

bool Estimator::interpolateVinsFuserPosition(double timestamp,
                                             Eigen::Vector3d &position) const
{
    if (tag_pose_prior_fuser_vins.empty())
        return false;

    auto right = std::lower_bound(
        tag_pose_prior_fuser_vins.begin(), tag_pose_prior_fuser_vins.end(),
        timestamp,
        [](const TagPosePriorFuserSample &sample, double value) {
            return sample.timestamp < value;
        });

    if (right != tag_pose_prior_fuser_vins.end() &&
        std::abs(right->timestamp - timestamp) <= 1e-9)
    {
        position = right->position;
        return true;
    }
    if (right == tag_pose_prior_fuser_vins.begin() ||
        right == tag_pose_prior_fuser_vins.end())
        return false;
    auto left = right;
    --left;
    const double support =
        std::max(std::abs(timestamp - left->timestamp),
                 std::abs(right->timestamp - timestamp));
    if (support > TAG_POSE_PRIOR_VINS_INFORMED_INTERP_MAX_SUPPORT ||
        right->timestamp <= left->timestamp)
        return false;
    const double alpha =
        (timestamp - left->timestamp) / (right->timestamp - left->timestamp);
    position = (1.0 - alpha) * left->position + alpha * right->position;
    return position.allFinite();
}

bool Estimator::fitTagPosePriorFuserTransform(Eigen::Matrix3d &rotation,
                                              Eigen::Vector3d &translation,
                                              double &rmse)
{
    tag_pose_prior_fuser_fit_ready = false;
    tag_pose_prior_fuser_fit_pairs = 0;
    tag_pose_prior_fuser_fit_inliers = 0;
    tag_pose_prior_fuser_fit_rmse = std::numeric_limits<double>::quiet_NaN();
    tag_pose_prior_fuser_effective_threshold =
        TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD;
    tag_pose_prior_fuser_gate_bypassed = false;

    if (tag_pose_prior_fuser_tags.empty() || tag_pose_prior_fuser_vins.size() < 2)
        return false;

    const double horizon = tag_pose_prior_fuser_vins.back().timestamp;
    const double min_timestamp = horizon - TAG_POSE_PRIOR_VINS_INFORMED_FIT_WINDOW;
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> source;
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>> target;
    for (const TagPosePriorFuserSample &tag : tag_pose_prior_fuser_tags)
    {
        if (!tag.temporal_keep || tag.timestamp < min_timestamp || tag.timestamp > horizon)
            continue;
        Eigen::Vector3d vins_position;
        if (!interpolateVinsFuserPosition(tag.timestamp, vins_position))
            continue;
        source.push_back(vins_position);
        target.push_back(tag.position);
    }

    const int min_pairs = std::max(1, TAG_POSE_PRIOR_VINS_INFORMED_MIN_PAIRS);
    tag_pose_prior_fuser_fit_pairs = static_cast<int>(source.size());
    if (static_cast<int>(source.size()) < min_pairs)
        return false;

    int min_keep_count = 0;
    if (TAG_POSE_PRIOR_VINS_INFORMED_MIN_KEEP_RATIO > 0.0)
    {
        min_keep_count = static_cast<int>(std::ceil(
            static_cast<double>(source.size()) *
            TAG_POSE_PRIOR_VINS_INFORMED_MIN_KEEP_RATIO));
        min_keep_count =
            std::min(static_cast<int>(source.size()),
                     std::max(min_pairs, min_keep_count));
    }

    auto estimate = [&](const std::vector<char> &keep,
                        Eigen::Matrix3d &fit_R,
                        Eigen::Vector3d &fit_t,
                        double &fit_rmse) {
        int count = 0;
        Eigen::Vector3d source_mean = Eigen::Vector3d::Zero();
        Eigen::Vector3d target_mean = Eigen::Vector3d::Zero();
        for (size_t i = 0; i < source.size(); ++i)
        {
            if (!keep[i])
                continue;
            source_mean += source[i];
            target_mean += target[i];
            ++count;
        }
        if (count < min_pairs)
            return false;
        source_mean /= static_cast<double>(count);
        target_mean /= static_cast<double>(count);

        Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
        for (size_t i = 0; i < source.size(); ++i)
        {
            if (!keep[i])
                continue;
            H += (source[i] - source_mean) *
                 (target[i] - target_mean).transpose();
        }
        Eigen::JacobiSVD<Eigen::Matrix3d> svd(
            H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3d V = svd.matrixV();
        fit_R = V * svd.matrixU().transpose();
        if (fit_R.determinant() < 0.0)
        {
            V.col(2) *= -1.0;
            fit_R = V * svd.matrixU().transpose();
        }
        fit_t = target_mean - fit_R * source_mean;

        double error2 = 0.0;
        for (size_t i = 0; i < source.size(); ++i)
        {
            if (!keep[i])
                continue;
            error2 += (fit_R * source[i] + fit_t - target[i]).squaredNorm();
        }
        fit_rmse = std::sqrt(error2 / static_cast<double>(count));
        return fit_R.allFinite() && fit_t.allFinite() && std::isfinite(fit_rmse);
    };

    std::vector<char> keep(source.size(), 1);
    Eigen::Matrix3d fit_R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d fit_t = Eigen::Vector3d::Zero();
    double fit_rmse = std::numeric_limits<double>::quiet_NaN();
    std::vector<double> residuals(source.size(), 0.0);
    auto updateResiduals = [&]() {
        for (size_t i = 0; i < source.size(); ++i)
            residuals[i] = (fit_R * source[i] + fit_t - target[i]).norm();
    };
    auto keepCount = [&]() {
        int count = 0;
        for (char value : keep)
            if (value)
                ++count;
        return count;
    };
    for (int iteration = 0; iteration < 3; ++iteration)
    {
        if (!estimate(keep, fit_R, fit_t, fit_rmse))
            return false;
        updateResiduals();

        std::vector<char> next_keep(source.size(), 0);
        int next_count = 0;
        for (size_t i = 0; i < source.size(); ++i)
        {
            if (residuals[i] <= TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD)
            {
                next_keep[i] = 1;
                ++next_count;
            }
        }
        if (next_count < min_pairs)
            break;
        if (next_keep == keep)
            break;
        keep.swap(next_keep);
    }

    if (!estimate(keep, fit_R, fit_t, fit_rmse))
        return false;
    updateResiduals();

    double effective_threshold = TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD;
    int inliers = keepCount();
    if (min_keep_count > 0 && inliers < min_keep_count)
    {
        std::vector<double> sorted_residuals = residuals;
        const int kth_index =
            std::min(static_cast<int>(sorted_residuals.size()) - 1,
                     std::max(0, min_keep_count - 1));
        std::nth_element(sorted_residuals.begin(),
                         sorted_residuals.begin() + kth_index,
                         sorted_residuals.end());
        effective_threshold =
            std::max(effective_threshold, sorted_residuals[kth_index]);
        for (size_t i = 0; i < source.size(); ++i)
            keep[i] = residuals[i] <= effective_threshold ? 1 : 0;
        inliers = keepCount();
        if (inliers >= min_pairs)
        {
            if (!estimate(keep, fit_R, fit_t, fit_rmse))
                return false;
            updateResiduals();
            sorted_residuals = residuals;
            std::nth_element(sorted_residuals.begin(),
                             sorted_residuals.begin() + kth_index,
                             sorted_residuals.end());
            effective_threshold = std::max(
                TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD,
                sorted_residuals[kth_index]);
            for (size_t i = 0; i < source.size(); ++i)
                keep[i] = residuals[i] <= effective_threshold ? 1 : 0;
            inliers = keepCount();
            if (inliers >= min_pairs)
            {
                if (!estimate(keep, fit_R, fit_t, fit_rmse))
                    return false;
                updateResiduals();
            }
        }
    }
    if (inliers < min_pairs)
        return false;

    rotation = fit_R;
    translation = fit_t;
    rmse = fit_rmse;
    tag_pose_prior_fuser_R_vio = fit_R;
    tag_pose_prior_fuser_t_vio = fit_t;
    tag_pose_prior_fuser_fit_ready = true;
    tag_pose_prior_fuser_fit_inliers = inliers;
    tag_pose_prior_fuser_fit_rmse = fit_rmse;
    tag_pose_prior_fuser_effective_threshold = effective_threshold;
    if (TAG_POSE_PRIOR_VINS_INFORMED_MAX_FIT_RMSE_FOR_GATE > 0.0 &&
        std::isfinite(fit_rmse) &&
        fit_rmse > TAG_POSE_PRIOR_VINS_INFORMED_MAX_FIT_RMSE_FOR_GATE)
    {
        tag_pose_prior_fuser_gate_bypassed = true;
    }
    return true;
}

bool Estimator::updateVinsInformedTagPosePriorOutput(int frame,
                                                     double frame_timestamp)
{
    latest_tag_pose_prior_output_valid = false;
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_VINS_INFORMED_OUTPUT_ENABLE ||
        frame < 0 || frame > WINDOW_SIZE || solver_flag != NON_LINEAR)
        return false;

    TagPosePriorFuserSample vins_sample;
    vins_sample.timestamp = frame_timestamp;
    vins_sample.position = Ps[frame];
    vins_sample.orientation = Eigen::Quaterniond(Rs[frame]).normalized();
    if (!vins_sample.position.allFinite() ||
        !vins_sample.orientation.coeffs().allFinite())
        return false;
    tag_pose_prior_fuser_vins.push_back(vins_sample);
    trimTagPosePriorFuserHistory(frame_timestamp);

    const size_t tag_start = tag_pose_prior_fuser_tags.size();
    for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
    {
        if (!measurement.valid || !measurement.position.allFinite())
            continue;
        Eigen::Quaterniond orientation = measurement.orientation;
        orientation.normalize();
        if (!orientation.coeffs().allFinite())
            continue;

        TagPosePriorFuserSample tag_sample;
        tag_sample.timestamp = measurement.timestamp;
        tag_sample.position = measurement.position;
        tag_sample.orientation = orientation;
        tag_sample.temporal_keep = tagPosePriorFuserTemporalKeep(tag_sample);
        tag_pose_prior_fuser_tags.push_back(tag_sample);
    }

    Eigen::Matrix3d fit_R;
    Eigen::Vector3d fit_t;
    double fit_rmse = std::numeric_limits<double>::quiet_NaN();
    const bool fit_ready = fitTagPosePriorFuserTransform(fit_R, fit_t, fit_rmse);
    if (!fit_ready)
    {
        ROS_INFO_THROTTLE(
            2.0,
            "VINS-informed tag output waiting for fit: tags=%zu vins=%zu "
            "pairs=%d min_pairs=%d",
            tag_pose_prior_fuser_tags.size(), tag_pose_prior_fuser_vins.size(),
            tag_pose_prior_fuser_fit_pairs,
            TAG_POSE_PRIOR_VINS_INFORMED_MIN_PAIRS);
        return false;
    }

    int accepted = 0;
    int rejected = 0;
    int temporal_rejected = 0;
    for (size_t i = tag_start; i < tag_pose_prior_fuser_tags.size(); ++i)
    {
        TagPosePriorFuserSample &tag = tag_pose_prior_fuser_tags[i];
        if (!tag.temporal_keep)
        {
            ++temporal_rejected;
            continue;
        }
        Eigen::Vector3d vins_position;
        if (!interpolateVinsFuserPosition(tag.timestamp, vins_position))
        {
            ++rejected;
            continue;
        }
        tag.residual = (fit_R * vins_position + fit_t - tag.position).norm();
        tag.vins_keep =
            tag_pose_prior_fuser_gate_bypassed ||
            tag.residual <= tag_pose_prior_fuser_effective_threshold;
        if (!tag.vins_keep)
        {
            ++rejected;
            continue;
        }
        TagPosePriorMeasurement output;
        output.timestamp = tag.timestamp;
        output.arrival_time = frame_timestamp;
        output.position = tag.position;
        output.orientation = tag.orientation;
        output.position_sigma =
            Eigen::Vector3d::Constant(TAG_POSE_PRIOR_POSITION_SIGMA);
        output.rotation_sigma =
            Eigen::Vector3d::Constant(TAG_POSE_PRIOR_ROTATION_SIGMA);
        output.valid = true;
        latest_tag_pose_prior_output = output;
        latest_tag_pose_prior_output_frame_timestamp = frame_timestamp;
        latest_tag_pose_prior_output_valid = true;
        ++accepted;
    }

    ROS_INFO_THROTTLE(
        2.0,
        "VINS-informed tag output: accepted=%d rejected=%d temporal_rejected=%d "
        "fit_pairs=%d inliers=%d fit_rmse=%.3fm threshold=%.3fm "
        "effective_threshold=%.3fm keep_ratio=%.3f bypass=%d",
        accepted, rejected, temporal_rejected, tag_pose_prior_fuser_fit_pairs,
        tag_pose_prior_fuser_fit_inliers, fit_rmse,
        TAG_POSE_PRIOR_VINS_INFORMED_CONSISTENCY_THRESHOLD,
        tag_pose_prior_fuser_effective_threshold,
        TAG_POSE_PRIOR_VINS_INFORMED_MIN_KEEP_RATIO,
        tag_pose_prior_fuser_gate_bypassed ? 1 : 0);
    return latest_tag_pose_prior_output_valid;
}

void Estimator::addTagPosePriorFactors(ceres::Problem &problem,
                                       ceres::LossFunction *loss_function,
                                       int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE || !map_alignment_initialized)
        return;
    if (TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE &&
        TAG_POSE_PRIOR_FUSION_CORRECTION_REPLACE_ABSOLUTE_ENABLE)
        return;

    auto mean3 = [](const Eigen::Vector3d &value) {
        return (value.x() + value.y() + value.z()) / 3.0;
    };
    auto inverseVarianceWeight = [](double sigma) {
        if (!std::isfinite(sigma) || sigma <= 0.0)
            return std::numeric_limits<double>::quiet_NaN();
        return 1.0 / (sigma * sigma);
    };
    auto appendHealthLog =
        [&](int frame, const TagPosePriorMeasurement &measurement,
            const TagPosePriorMeasurement *adjusted,
            const TagPosePriorConfidenceStats &stats) {
            if (!TAG_POSE_PRIOR_HEALTH_LOG_ENABLE ||
                TAG_POSE_PRIOR_HEALTH_LOG_PATH.empty())
                return;
            std::ifstream existing(TAG_POSE_PRIOR_HEALTH_LOG_PATH,
                                   std::ios::binary);
            const bool needs_header =
                !existing.good() ||
                existing.peek() == std::ifstream::traits_type::eof();
            existing.close();
            std::ofstream fout(TAG_POSE_PRIOR_HEALTH_LOG_PATH, std::ios::app);
            if (!fout.is_open())
                return;
            if (needs_header)
            {
                fout << "solve_timestamp,window_frame,measurement_timestamp,status,"
                     << "translation_error_m,rotation_error_deg,temporal_error_m,"
                     << "covariance_scale,tag_self_scale,vio_consistency_scale,"
                     << "tag_self_confidence,vio_consistency_confidence,"
                     << "final_sigma_scale,input_position_sigma_mean_m,"
                     << "input_rotation_sigma_mean_deg,final_position_sigma_mean_m,"
                     << "final_rotation_sigma_mean_deg,final_position_weight_mean,"
                     << "final_rotation_weight_mean,vio_consistency_used,"
                     << "vins_healthy,map_alignment_initialized,solver_flag,"
                     << "confidence_enable,self_confidence_enable,"
                     << "covariance_confidence_enable,temporal_confidence_enable,"
                     << "vio_consistency_enable,factor_mode\n";
            }
            const Eigen::Vector3d final_position_sigma =
                adjusted ? adjusted->position_sigma : measurement.position_sigma;
            const Eigen::Vector3d final_rotation_sigma =
                adjusted ? adjusted->rotation_sigma : measurement.rotation_sigma;
            const double final_position_sigma_mean =
                mean3(final_position_sigma);
            const double final_rotation_sigma_mean =
                mean3(final_rotation_sigma);
            const double solve_timestamp =
                (max_frame >= 0 && max_frame <= WINDOW_SIZE)
                    ? Headers[max_frame]
                    : measurement.timestamp;
            fout << std::setprecision(12)
                 << solve_timestamp << ','
                 << frame << ','
                 << measurement.timestamp << ','
                 << stats.status << ','
                 << stats.translation_error << ','
                 << stats.rotation_error * 180.0 / M_PI << ','
                 << stats.temporal_error << ','
                 << stats.covariance_scale << ','
                 << stats.tag_self_scale << ','
                 << stats.vio_consistency_scale << ','
                 << stats.tag_self_confidence << ','
                 << stats.vio_consistency_confidence << ','
                 << stats.sigma_scale << ','
                 << mean3(measurement.position_sigma) << ','
                 << mean3(measurement.rotation_sigma) * 180.0 / M_PI << ','
                 << final_position_sigma_mean << ','
                 << final_rotation_sigma_mean * 180.0 / M_PI << ','
                 << inverseVarianceWeight(final_position_sigma_mean) << ','
                 << inverseVarianceWeight(final_rotation_sigma_mean) << ','
                 << (stats.vio_consistency_used ? 1 : 0) << ','
                 << (stats.vins_healthy ? 1 : 0) << ','
                 << (map_alignment_initialized ? 1 : 0) << ','
                 << static_cast<int>(solver_flag) << ','
                 << TAG_POSE_PRIOR_CONFIDENCE_ENABLE << ','
                 << TAG_POSE_PRIOR_SELF_CONFIDENCE_ENABLE << ','
                 << TAG_POSE_PRIOR_COVARIANCE_CONFIDENCE_ENABLE << ','
                 << TAG_POSE_PRIOR_TEMPORAL_CONFIDENCE_ENABLE << ','
                 << TAG_POSE_PRIOR_VIO_CONSISTENCY_ENABLE << ','
                 << TAG_POSE_PRIOR_FACTOR_MODE << '\n';
        };

    int factor_count = 0;
    int invalid_count = 0;
    int outlier_count = 0;
    int scaled_count = 0;
    int temporal_scaled_count = 0;
    int soft_gate_scaled_count = 0;
    for (int frame = 0; frame <= max_frame; ++frame)
    {
        for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
        {
            if (!measurement.valid)
            {
                ++invalid_count;
                TagPosePriorConfidenceStats stats;
                stats.status = "invalid_measurement";
                appendHealthLog(frame, measurement, nullptr, stats);
                continue;
            }
            TagPosePriorMeasurement adjusted_measurement;
            TagPosePriorConfidenceStats stats;
            if (!prepareTagPosePriorForFactor(frame, measurement,
                                              adjusted_measurement, stats))
            {
                ++outlier_count;
                appendHealthLog(frame, measurement, nullptr, stats);
                continue;
            }
            if (stats.sigma_scale > 1.0001)
            {
                ++scaled_count;
                if (stats.temporal_used &&
                    std::isfinite(stats.temporal_error) &&
                    stats.temporal_error > TAG_POSE_PRIOR_TEMPORAL_THRESHOLD)
                    ++temporal_scaled_count;
                if (stats.vio_consistency_used && stats.vio_consistency_scale > 1.0001)
                    ++soft_gate_scaled_count;
            }

            const double normalized_sigma_scale =
                tagPosePriorNormalizedTagSigmaScale(frame);
            if (std::abs(normalized_sigma_scale - 1.0) > 1e-9)
            {
                adjusted_measurement.position_sigma =
                    (adjusted_measurement.position_sigma *
                     normalized_sigma_scale)
                        .cwiseMax(Eigen::Vector3d::Constant(1e-6));
                adjusted_measurement.rotation_sigma =
                    (adjusted_measurement.rotation_sigma *
                     normalized_sigma_scale)
                        .cwiseMax(Eigen::Vector3d::Constant(1e-6));
                stats.sigma_scale *= normalized_sigma_scale;
                ++scaled_count;
            }

            if (TAG_POSE_PRIOR_FACTOR_MODE == "vio_body")
            {
                const Eigen::Quaterniond q_vio_map(map_R_vio.transpose());
                const Eigen::Vector3d body_position =
                    tagPosePriorBodyPosition(adjusted_measurement);
                const Eigen::Vector3d vio_position =
                    map_R_vio.transpose() * (body_position - map_t_vio);
                const Eigen::Quaterniond vio_orientation =
                    (q_vio_map * adjusted_measurement.orientation).normalized();
                ceres::CostFunction *factor = new TagPosePriorFactor(
                    vio_position, vio_orientation,
                    adjusted_measurement.position_sigma,
                    adjusted_measurement.rotation_sigma);
                problem.AddResidualBlock(factor, loss_function, para_Pose[frame]);
            }
            else
            {
                ceres::CostFunction *factor = TagBodyPosePriorFactor::Create(
                    tagPosePriorBodyPosition(adjusted_measurement),
                    adjusted_measurement.orientation,
                    adjusted_measurement.position_sigma,
                    adjusted_measurement.rotation_sigma);
                problem.AddResidualBlock(factor, loss_function, para_Pose[frame], para_MapToVio);
            }
            ++factor_count;
            appendHealthLog(frame, measurement, &adjusted_measurement, stats);
        }
    }
    ROS_INFO_THROTTLE(2.0,
                      "Tag pose priors: added=%d outlier_skipped=%d invalid_skipped=%d "
                      "scaled=%d temporal_scaled=%d soft_scaled=%d mode=%s "
                      "gate=%.3fm/%.3fdeg confidence=%d",
                      factor_count, outlier_count, invalid_count, scaled_count,
                      temporal_scaled_count, soft_gate_scaled_count,
                      TAG_POSE_PRIOR_FACTOR_MODE.c_str(),
                      TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR,
                      TAG_POSE_PRIOR_MAX_ROTATION_ERROR * 180.0 / M_PI,
                      TAG_POSE_PRIOR_CONFIDENCE_ENABLE);
}

bool Estimator::representativeTagPosePriorPosition(int frame,
                                                   Eigen::Vector3d &position,
                                                   double &timestamp) const
{
    if (frame < 0 || frame > WINDOW_SIZE)
        return false;

    Eigen::Vector3d sum_position = Eigen::Vector3d::Zero();
    double sum_timestamp = 0.0;
    int count = 0;
    for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
    {
        if (!measurement.valid || !measurement.position.allFinite() ||
            !std::isfinite(measurement.timestamp))
            continue;
        sum_position += tagPosePriorBodyPosition(measurement);
        sum_timestamp += measurement.timestamp;
        ++count;
    }
    if (count == 0)
        return false;

    position = sum_position / static_cast<double>(count);
    timestamp = sum_timestamp / static_cast<double>(count);
    return position.allFinite() && std::isfinite(timestamp);
}

bool Estimator::representativePreparedTagPosePriorPosition(
    int frame, Eigen::Vector3d &position, double &timestamp,
    double &sigma_scale) const
{
    if (frame < 0 || frame > WINDOW_SIZE)
        return false;

    bool has_best = false;
    double best_sigma = std::numeric_limits<double>::infinity();
    Eigen::Vector3d best_position = Eigen::Vector3d::Zero();
    double best_timestamp = 0.0;
    double best_sigma_scale = 1.0;
    const double reference_sigma =
        std::max(1e-9, TAG_POSE_PRIOR_POSITION_SIGMA);
    const double normalized_sigma_scale =
        tagPosePriorNormalizedTagSigmaScale(frame);

    for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
    {
        TagPosePriorMeasurement adjusted_measurement;
        TagPosePriorConfidenceStats stats;
        if (!prepareTagPosePriorForFactor(frame, measurement,
                                          adjusted_measurement, stats))
            continue;
        const Eigen::Vector3d body_position =
            tagPosePriorBodyPosition(adjusted_measurement);
        if (!body_position.allFinite() ||
            !std::isfinite(adjusted_measurement.timestamp))
            continue;

        const double candidate_sigma =
            (adjusted_measurement.position_sigma.x() +
             adjusted_measurement.position_sigma.y() +
             adjusted_measurement.position_sigma.z()) /
            3.0;
        if (!std::isfinite(candidate_sigma) ||
            candidate_sigma >= best_sigma)
            continue;

        best_sigma = candidate_sigma;
        best_position = body_position;
        best_timestamp = adjusted_measurement.timestamp;
        best_sigma_scale =
            std::max(maxRelativeSigma(adjusted_measurement.position_sigma,
                                      reference_sigma),
                     normalized_sigma_scale);
        has_best = true;
    }

    if (!has_best)
        return false;

    position = best_position;
    timestamp = best_timestamp;
    sigma_scale = std::max(1.0, best_sigma_scale);
    return position.allFinite() && std::isfinite(timestamp) &&
           std::isfinite(sigma_scale);
}

bool Estimator::nearestTagPosePriorHistoryPosition(
    int frame, double target_timestamp, double max_dt,
    Eigen::Vector3d &position, double &timestamp, double &sigma_scale)
{
    if (frame < 0 || frame > WINDOW_SIZE || max_dt <= 0.0 ||
        !std::isfinite(target_timestamp))
        return false;

    bool has_candidate = false;
    double best_dt = std::numeric_limits<double>::infinity();
    TagPosePriorMeasurement best_measurement;
    {
        std::lock_guard<std::mutex> lock(mBuf);
        for (const TagPosePriorMeasurement &measurement : tagPosePriorHistory)
        {
            if (!measurement.valid || !std::isfinite(measurement.timestamp))
                continue;
            const double dt = std::abs(measurement.timestamp - target_timestamp);
            if (dt > max_dt || dt >= best_dt)
                continue;
            best_dt = dt;
            best_measurement = measurement;
            has_candidate = true;
        }
    }

    if (!has_candidate)
        return false;

    TagPosePriorMeasurement adjusted_measurement;
    TagPosePriorConfidenceStats stats;
    if (!prepareTagPosePriorForFactor(frame, best_measurement,
                                      adjusted_measurement, stats))
        return false;

    const Eigen::Vector3d body_position =
        tagPosePriorBodyPosition(adjusted_measurement);
    if (!body_position.allFinite() ||
        !std::isfinite(adjusted_measurement.timestamp))
        return false;

    const double reference_sigma =
        std::max(1e-9, TAG_POSE_PRIOR_POSITION_SIGMA);
    const double normalized_sigma_scale =
        tagPosePriorNormalizedTagSigmaScale(frame);
    position = body_position;
    timestamp = adjusted_measurement.timestamp;
    sigma_scale =
        std::max(1.0,
                 std::max(maxRelativeSigma(adjusted_measurement.position_sigma,
                                           reference_sigma),
                          normalized_sigma_scale));
    return std::isfinite(sigma_scale);
}

bool Estimator::fusionCorrectionPriorPosition(
    int frame, Eigen::Vector3d &position, double &timestamp,
    double &sigma_scale)
{
    if (frame < 0 || frame > WINDOW_SIZE)
        return false;

    if (TAG_POSE_PRIOR_FUSION_CORRECTION_RAW_PRIOR_ENABLE &&
        fusionPositionPriorPosition(frame, position, timestamp, sigma_scale))
        return true;

    if (TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_ENABLE &&
        Headers[frame] > 0.0)
    {
        const double target_timestamp =
            Headers[frame] + TAG_POSE_PRIOR_OUTPUT_TIME_OFFSET +
            TAG_POSE_PRIOR_INPUT_TIME_OFFSET;
        if (nearestTagPosePriorHistoryPosition(
                frame, target_timestamp,
                TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_MAX_DT,
                position, timestamp, sigma_scale))
            return true;
    }

    return representativePreparedTagPosePriorPosition(frame, position,
                                                      timestamp, sigma_scale);
}

bool Estimator::fusionPositionPriorPosition(
    int frame, Eigen::Vector3d &position, double &timestamp,
    double &sigma_scale)
{
    if (frame < 0 || frame > WINDOW_SIZE)
        return false;

    const double reference_sigma =
        std::max(1e-9, TAG_POSE_PRIOR_POSITION_SIGMA);
    const double normalized_sigma_scale =
        tagPosePriorNormalizedTagSigmaScale(frame);
    auto acceptMeasurement = [&](const TagPosePriorMeasurement &measurement) {
        if (!measurement.valid || !std::isfinite(measurement.timestamp))
            return false;
        const Eigen::Vector3d body_position =
            tagPosePriorBodyPosition(measurement);
        if (!body_position.allFinite())
            return false;
        position = body_position;
        timestamp = measurement.timestamp;
        sigma_scale = std::max(
            1.0,
            std::max(maxRelativeSigma(measurement.position_sigma,
                                      reference_sigma),
                     normalized_sigma_scale));
        return std::isfinite(sigma_scale);
    };

    if (TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_ENABLE &&
        Headers[frame] > 0.0 &&
        TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_MAX_DT > 0.0)
    {
        const double target_timestamp =
            Headers[frame] + TAG_POSE_PRIOR_OUTPUT_TIME_OFFSET +
            TAG_POSE_PRIOR_INPUT_TIME_OFFSET;
        bool has_candidate = false;
        double best_dt = std::numeric_limits<double>::infinity();
        TagPosePriorMeasurement best_measurement;
        {
            std::lock_guard<std::mutex> lock(mBuf);
            for (const TagPosePriorMeasurement &measurement :
                 tagPosePriorHistory)
            {
                if (!measurement.valid ||
                    !std::isfinite(measurement.timestamp))
                    continue;
                const double dt =
                    std::abs(measurement.timestamp - target_timestamp);
                if (dt > TAG_POSE_PRIOR_FUSION_CORRECTION_NEAREST_MAX_DT ||
                    dt >= best_dt)
                    continue;
                best_dt = dt;
                best_measurement = measurement;
                has_candidate = true;
            }
        }
        if (has_candidate && acceptMeasurement(best_measurement))
            return true;
    }

    bool has_best = false;
    double best_sigma = std::numeric_limits<double>::infinity();
    TagPosePriorMeasurement best_measurement;
    for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
    {
        if (!measurement.valid || !measurement.position.allFinite() ||
            !std::isfinite(measurement.timestamp))
            continue;
        const double candidate_sigma =
            (measurement.position_sigma.x() + measurement.position_sigma.y() +
             measurement.position_sigma.z()) /
            3.0;
        if (!std::isfinite(candidate_sigma) ||
            candidate_sigma >= best_sigma)
            continue;
        best_sigma = candidate_sigma;
        best_measurement = measurement;
        has_best = true;
    }
    return has_best && acceptMeasurement(best_measurement);
}

Eigen::Vector3d Estimator::tagPosePriorBodyPosition(
    const TagPosePriorMeasurement &measurement) const
{
    Eigen::Quaterniond orientation = measurement.orientation;
    orientation.normalize();
    if (!orientation.coeffs().allFinite())
        return measurement.position;
    return measurement.position - orientation * TAG_POSE_PRIOR_BODY_TRANSLATION;
}

void Estimator::updateTagPosePriorNormalizedWeights(int max_frame)
{
    for (int frame = 0; frame <= WINDOW_SIZE; ++frame)
    {
        tag_pose_prior_normalized_tag_weight[frame] = 0.0;
        tag_pose_prior_normalized_vio_weight[frame] = 1.0;
    }

    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_NORMALIZED_WEIGHT_ENABLE ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    const double min_tag_weight =
        std::max(0.0, std::min(0.999, TAG_POSE_PRIOR_NORMALIZED_MIN_TAG_WEIGHT));
    const double min_vio_weight =
        std::max(0.0, std::min(0.999, TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT));
    const double max_tag_weight = std::max(min_tag_weight, 1.0 - min_vio_weight);

    int weighted_frames = 0;
    double sum_tag_weight = 0.0;
    double min_vio = 1.0;

    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        double best_tag_confidence = 0.0;
        for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
        {
            if (!measurement.valid)
                continue;
            TagPosePriorMeasurement adjusted_measurement;
            TagPosePriorConfidenceStats stats;
            if (!prepareTagPosePriorForFactor(frame, measurement,
                                              adjusted_measurement, stats))
                continue;
            double confidence = stats.tag_self_confidence;
            if (!std::isfinite(confidence) || confidence < 0.0)
                confidence = confidenceFromScale(stats.sigma_scale);
            if (!std::isfinite(confidence) || confidence < 0.0)
                confidence = 0.0;
            best_tag_confidence = std::max(best_tag_confidence,
                                           std::min(1.0, confidence));
        }

        if (best_tag_confidence <= 0.0)
            continue;

        const double tag_score =
            best_tag_confidence *
            std::max(0.0, TAG_POSE_PRIOR_NORMALIZED_TAG_GAIN);
        const double vio_score =
            std::max(0.0, TAG_POSE_PRIOR_NORMALIZED_VIO_CONFIDENCE);
        const double score_sum = tag_score + vio_score;
        if (score_sum <= 0.0)
            continue;

        double tag_weight = tag_score / score_sum;
        tag_weight = std::max(min_tag_weight,
                              std::min(max_tag_weight, tag_weight));
        const double vio_weight =
            std::max(min_vio_weight, std::min(1.0, 1.0 - tag_weight));

        tag_pose_prior_normalized_tag_weight[frame] = tag_weight;
        tag_pose_prior_normalized_vio_weight[frame] = vio_weight;
        ++weighted_frames;
        sum_tag_weight += tag_weight;
        min_vio = std::min(min_vio, vio_weight);
    }

    if (weighted_frames > 0)
    {
        ROS_INFO_THROTTLE(
            2.0,
            "Tag/VIO normalized weights: frames=%d mean_tag=%.3f min_vio=%.3f "
            "tag_gain=%.3f vio_conf=%.3f ref_tag=%.3f floors=%.3f/%.3f",
            weighted_frames, sum_tag_weight / weighted_frames, min_vio,
            TAG_POSE_PRIOR_NORMALIZED_TAG_GAIN,
            TAG_POSE_PRIOR_NORMALIZED_VIO_CONFIDENCE,
            TAG_POSE_PRIOR_NORMALIZED_REFERENCE_TAG_WEIGHT,
            TAG_POSE_PRIOR_NORMALIZED_MIN_TAG_WEIGHT,
            TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT);
    }
}

double Estimator::tagPosePriorNormalizedTagSigmaScale(int frame) const
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_NORMALIZED_WEIGHT_ENABLE ||
        frame < 0 || frame > WINDOW_SIZE)
        return 1.0;

    const double tag_weight = tag_pose_prior_normalized_tag_weight[frame];
    if (!std::isfinite(tag_weight) || tag_weight <= 0.0)
        return 1.0;

    const double reference =
        std::max(1e-6, std::min(0.999999,
                                TAG_POSE_PRIOR_NORMALIZED_REFERENCE_TAG_WEIGHT));
    const double sigma_scale = std::sqrt(reference / std::max(1e-9, tag_weight));
    return std::isfinite(sigma_scale) ? sigma_scale : 1.0;
}

double Estimator::tagPosePriorNormalizedVioResidualScale(int frame_i,
                                                         int frame_j) const
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_NORMALIZED_WEIGHT_ENABLE)
        return 1.0;

    auto frame_weight = [&](int frame) {
        if (frame < 0 || frame > WINDOW_SIZE)
            return 1.0;
        const double weight = tag_pose_prior_normalized_vio_weight[frame];
        return std::isfinite(weight) ? weight : 1.0;
    };

    const double vio_weight =
        std::min(frame_weight(frame_i), frame_weight(frame_j));
    const double reference =
        std::max(1e-6, 1.0 -
                           std::min(0.999999,
                                    std::max(1e-6,
                                             TAG_POSE_PRIOR_NORMALIZED_REFERENCE_TAG_WEIGHT)));
    const double min_scale =
        std::max(1e-9, TAG_POSE_PRIOR_NORMALIZED_MIN_VIO_WEIGHT);
    const double scale = std::max(min_scale, std::min(1.0, vio_weight / reference));
    return std::isfinite(scale) ? scale : 1.0;
}

void Estimator::seedTagPosePriorInitialGuess(int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_SEED_ENABLE || !map_alignment_initialized)
        return;

    const double position_alpha =
        std::max(0.0, std::min(1.0, TAG_POSE_PRIOR_SEED_ALPHA));
    const double rotation_alpha =
        std::max(0.0, std::min(1.0, TAG_POSE_PRIOR_SEED_ROTATION_ALPHA));
    if (position_alpha <= 0.0 && rotation_alpha <= 0.0)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    int seeded = 0;
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        Eigen::Vector3d representative_position = Eigen::Vector3d::Zero();
        double representative_timestamp = 0.0;
        if (!representativeTagPosePriorPosition(frame, representative_position,
                                                representative_timestamp))
            continue;

        const Eigen::Vector3d target_vio_position =
            map_R_vio.transpose() * (representative_position - map_t_vio);
        if (target_vio_position.allFinite() && position_alpha > 0.0)
        {
            para_Pose[frame][0] =
                (1.0 - position_alpha) * para_Pose[frame][0] +
                position_alpha * target_vio_position.x();
            para_Pose[frame][1] =
                (1.0 - position_alpha) * para_Pose[frame][1] +
                position_alpha * target_vio_position.y();
            para_Pose[frame][2] =
                (1.0 - position_alpha) * para_Pose[frame][2] +
                position_alpha * target_vio_position.z();
        }

        if (rotation_alpha > 0.0)
        {
            for (const TagPosePriorMeasurement &measurement :
                 tag_pose_priors[frame])
            {
                if (!measurement.valid ||
                    !measurement.orientation.coeffs().allFinite())
                    continue;
                const Eigen::Quaterniond current(
                    para_Pose[frame][6], para_Pose[frame][3],
                    para_Pose[frame][4], para_Pose[frame][5]);
                const Eigen::Quaterniond target_vio_orientation =
                    (Eigen::Quaterniond(map_R_vio.transpose()) *
                     measurement.orientation).normalized();
                const Eigen::Quaterniond seeded_orientation =
                    current.normalized()
                        .slerp(rotation_alpha, target_vio_orientation)
                        .normalized();
                para_Pose[frame][3] = seeded_orientation.x();
                para_Pose[frame][4] = seeded_orientation.y();
                para_Pose[frame][5] = seeded_orientation.z();
                para_Pose[frame][6] = seeded_orientation.w();
                break;
            }
        }
        ++seeded;
    }

    ROS_INFO_THROTTLE(2.0,
                      "Seeded tag pose prior initial guess: frames=%d "
                      "alpha=%.3f rotation_alpha=%.3f",
                      seeded, position_alpha, rotation_alpha);
}

void Estimator::seedTagPosePriorFusionPositions(int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_FUSION_POSITION_ENABLE ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    int tag_seeded = 0;
    int vio_seeded = 0;
    int preserved = 0;
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        const Eigen::Vector3d vio_position(
            para_Pose[frame][0], para_Pose[frame][1], para_Pose[frame][2]);
        Eigen::Vector3d seed_position =
            map_R_vio * vio_position + map_t_vio;
        const Eigen::Vector3d existing_position(
            para_TagFusionPosition[frame][0],
            para_TagFusionPosition[frame][1],
            para_TagFusionPosition[frame][2]);

        Eigen::Vector3d tag_position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        double sigma_scale = 1.0;
        if (fusionPositionPriorPosition(frame, tag_position, timestamp,
                                        sigma_scale) &&
            tag_position.allFinite())
        {
            seed_position = tag_position;
            ++tag_seeded;
        }
        else if (existing_position.allFinite() &&
                 existing_position.squaredNorm() > 1e-18)
        {
            seed_position = existing_position;
            ++preserved;
        }
        else
        {
            ++vio_seeded;
        }

        if (!seed_position.allFinite())
            continue;
        para_TagFusionPosition[frame][0] = seed_position.x();
        para_TagFusionPosition[frame][1] = seed_position.y();
        para_TagFusionPosition[frame][2] = seed_position.z();
    }

    ROS_INFO_THROTTLE(
        2.0,
        "Seeded tag fusion positions: tag=%d preserved=%d vio=%d frame_max=%d",
        tag_seeded, preserved, vio_seeded, capped_frame);
}

void Estimator::seedTagPosePriorFusionCorrections(int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    int seeded = 0;
    double max_norm = 0.0;
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        Eigen::Vector3d tag_position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        double sigma_scale = 1.0;
        if (!fusionPositionPriorPosition(frame, tag_position, timestamp,
                                         sigma_scale))
            continue;

        const Eigen::Vector3d target_vio_position =
            map_R_vio.transpose() * (tag_position - map_t_vio);
        if (!target_vio_position.allFinite())
            continue;

        const Eigen::Vector3d current_position(
            para_Pose[frame][0], para_Pose[frame][1], para_Pose[frame][2]);
        const Eigen::Vector3d correction =
            target_vio_position - current_position;
        if (!correction.allFinite())
            continue;

        para_TagCorrection[frame][0] = correction.x();
        para_TagCorrection[frame][1] = correction.y();
        para_TagCorrection[frame][2] = correction.z();
        max_norm = std::max(max_norm, correction.norm());
        ++seeded;
    }

    ROS_INFO_THROTTLE(2.0,
                      "Seeded tag fusion corrections: frames=%d max_norm=%.4fm",
                      seeded, max_norm);
}

void Estimator::seedTagPosePriorFusionCorrectionVelocities(int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE ||
        !TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ENABLE ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    int seeded = 0;
    int skipped_gap = 0;
    double max_speed = 0.0;
    int previous_frame = -1;
    double previous_timestamp = 0.0;
    Eigen::Vector3d previous_correction = Eigen::Vector3d::Zero();

    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        Eigen::Vector3d tag_position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        double sigma_scale = 1.0;
        if (!fusionCorrectionPriorPosition(frame, tag_position, timestamp,
                                           sigma_scale))
            continue;

        const Eigen::Vector3d target_vio_position =
            map_R_vio.transpose() * (tag_position - map_t_vio);
        if (!target_vio_position.allFinite())
            continue;

        const Eigen::Vector3d current_position(
            para_Pose[frame][0], para_Pose[frame][1], para_Pose[frame][2]);
        const Eigen::Vector3d correction =
            target_vio_position - current_position;
        if (!correction.allFinite())
            continue;

        if (previous_frame >= 0)
        {
            const double dt = timestamp - previous_timestamp;
            if (dt > 1e-6 &&
                dt <= TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_DT)
            {
                const Eigen::Vector3d velocity =
                    (correction - previous_correction) / dt;
                if (velocity.allFinite())
                {
                    para_TagCorrectionVelocity[previous_frame][0] =
                        velocity.x();
                    para_TagCorrectionVelocity[previous_frame][1] =
                        velocity.y();
                    para_TagCorrectionVelocity[previous_frame][2] =
                        velocity.z();
                    para_TagCorrectionVelocity[frame][0] = velocity.x();
                    para_TagCorrectionVelocity[frame][1] = velocity.y();
                    para_TagCorrectionVelocity[frame][2] = velocity.z();
                    max_speed = std::max(max_speed, velocity.norm());
                    ++seeded;
                }
            }
            else
            {
                ++skipped_gap;
            }
        }

        previous_frame = frame;
        previous_timestamp = timestamp;
        previous_correction = correction;
    }

    ROS_INFO_THROTTLE(
        2.0,
        "Seeded tag fusion correction velocities: pairs=%d skipped_gap=%d "
        "max_speed=%.4fmps max_dt=%.3fs",
        seeded, skipped_gap, max_speed,
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_DT);
}

void Estimator::refineMapAlignmentFromTagPosePriors(int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ENABLE ||
        !map_alignment_initialized)
        return;

    struct PositionPair
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Vector3d vio = Eigen::Vector3d::Zero();
        Eigen::Vector3d tag = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
    };

    std::vector<PositionPair, Eigen::aligned_allocator<PositionPair>> pairs;
    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        Eigen::Vector3d tag_position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        if (!representativeTagPosePriorPosition(frame, tag_position, timestamp))
            continue;
        if (!Ps[frame].allFinite() || !tag_position.allFinite())
            continue;
        PositionPair pair;
        pair.vio = Ps[frame];
        pair.tag = tag_position;
        pair.timestamp = timestamp;
        pairs.push_back(pair);
    }

    const int min_pairs =
        std::max(2, TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MIN_PAIRS);
    if (static_cast<int>(pairs.size()) < min_pairs)
        return;

    auto residual = [](const Eigen::Matrix3d &R, const Eigen::Vector3d &t,
                       const PositionPair &pair) {
        return (t + R * pair.vio - pair.tag).norm();
    };

    auto percentile = [](std::vector<double> values, double ratio) {
        if (values.empty())
            return std::numeric_limits<double>::quiet_NaN();
        std::sort(values.begin(), values.end());
        const size_t index = static_cast<size_t>(
            std::floor(std::max(0.0, std::min(1.0, ratio)) *
                       static_cast<double>(values.size() - 1)));
        return values[index];
    };

    auto residualStats = [&](const Eigen::Matrix3d &R, const Eigen::Vector3d &t,
                             const std::vector<int> &indices, double &median,
                             double &p90) {
        std::vector<double> residuals;
        residuals.reserve(indices.size());
        for (int index : indices)
            residuals.push_back(residual(R, t, pairs[index]));
        median = percentile(residuals, 0.50);
        p90 = percentile(residuals, 0.90);
    };

    std::vector<int> active;
    active.reserve(pairs.size());
    const double pair_gate = TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_PAIR_ERROR;
    for (int index = 0; index < static_cast<int>(pairs.size()); ++index)
    {
        if (residual(map_R_vio, map_t_vio, pairs[index]) <= pair_gate)
            active.push_back(index);
    }
    if (static_cast<int>(active.size()) < min_pairs)
    {
        active.clear();
        for (int index = 0; index < static_cast<int>(pairs.size()); ++index)
            active.push_back(index);
    }

    auto solveRigidAlignment =
        [&](const std::vector<int> &indices, Eigen::Matrix3d &R,
            Eigen::Vector3d &t) {
            if (static_cast<int>(indices.size()) < min_pairs)
                return false;
            Eigen::Vector3d vio_mean = Eigen::Vector3d::Zero();
            Eigen::Vector3d tag_mean = Eigen::Vector3d::Zero();
            for (int index : indices)
            {
                vio_mean += pairs[index].vio;
                tag_mean += pairs[index].tag;
            }
            vio_mean /= static_cast<double>(indices.size());
            tag_mean /= static_cast<double>(indices.size());

            Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
            for (int index : indices)
            {
                H += (pairs[index].vio - vio_mean) *
                     (pairs[index].tag - tag_mean).transpose();
            }
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(
                H, Eigen::ComputeFullU | Eigen::ComputeFullV);
            if (svd.matrixU().cols() != 3 || svd.matrixV().cols() != 3)
                return false;
            R = svd.matrixV() * svd.matrixU().transpose();
            if (R.determinant() < 0.0)
            {
                Eigen::Matrix3d V = svd.matrixV();
                V.col(2) *= -1.0;
                R = V * svd.matrixU().transpose();
            }
            t = tag_mean - R * vio_mean;
            return R.allFinite() && t.allFinite();
        };

    Eigen::Matrix3d candidate_R = map_R_vio;
    Eigen::Vector3d candidate_t = map_t_vio;
    for (int iteration = 0; iteration < 3; ++iteration)
    {
        if (!solveRigidAlignment(active, candidate_R, candidate_t))
            return;
        std::vector<int> next_active;
        next_active.reserve(pairs.size());
        for (int index = 0; index < static_cast<int>(pairs.size()); ++index)
        {
            if (residual(candidate_R, candidate_t, pairs[index]) <= pair_gate)
                next_active.push_back(index);
        }
        if (static_cast<int>(next_active.size()) < min_pairs ||
            next_active.size() == active.size())
            break;
        active.swap(next_active);
    }

    double before_median = 0.0;
    double before_p90 = 0.0;
    double after_median = 0.0;
    double after_p90 = 0.0;
    residualStats(map_R_vio, map_t_vio, active, before_median, before_p90);
    residualStats(candidate_R, candidate_t, active, after_median, after_p90);
    if (!std::isfinite(after_median) || !std::isfinite(before_median) ||
        after_median > before_median)
        return;

    const double translation_step = (candidate_t - map_t_vio).norm();
    const double rotation_step =
        quaternionLog(Eigen::Quaterniond(map_R_vio.transpose() * candidate_R)).norm();
    if ((TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_TRANSLATION_STEP > 0.0 &&
         translation_step > TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_TRANSLATION_STEP) ||
        (TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_ROTATION_STEP > 0.0 &&
         rotation_step > TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_ROTATION_STEP))
    {
        ROS_INFO_THROTTLE(2.0,
                          "Tag pose prior map alignment refine skipped by step gate: "
                          "pairs=%zu active=%zu step=%.4fm/%.3fdeg gate=%.4fm/%.3fdeg "
                          "median %.4f->%.4fm p90 %.4f->%.4fm",
                          pairs.size(), active.size(), translation_step,
                          rotation_step * 180.0 / M_PI,
                          TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_TRANSLATION_STEP,
                          TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_MAX_ROTATION_STEP *
                              180.0 / M_PI,
                          before_median, after_median, before_p90, after_p90);
        return;
    }

    const double alpha =
        std::max(0.0, std::min(1.0, TAG_POSE_PRIOR_MAP_ALIGNMENT_REFINE_ALPHA));
    const Eigen::Quaterniond current_q(map_R_vio);
    const Eigen::Quaterniond target_q(candidate_R);
    map_R_vio = current_q.slerp(alpha, target_q).normalized().toRotationMatrix();
    map_t_vio = (1.0 - alpha) * map_t_vio + alpha * candidate_t;
    poseToArray(map_t_vio, map_R_vio, para_MapToVio);

    double applied_median = 0.0;
    double applied_p90 = 0.0;
    residualStats(map_R_vio, map_t_vio, active, applied_median, applied_p90);
    ROS_INFO_THROTTLE(2.0,
                      "Tag pose prior map alignment refined: pairs=%zu active=%zu "
                      "alpha=%.3f step=%.4fm/%.3fdeg median %.4f->%.4f->%.4fm "
                      "p90 %.4f->%.4f->%.4fm",
                      pairs.size(), active.size(), alpha, translation_step,
                      rotation_step * 180.0 / M_PI,
                      before_median, after_median, applied_median,
                      before_p90, after_p90, applied_p90);
}

void Estimator::applyTagPosePriorStateCorrection(int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_STATE_CORRECTION_ENABLE ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    const int first_frame =
        TAG_POSE_PRIOR_STATE_CORRECTION_SCOPE == "window" ? 0 : capped_frame;
    const double position_alpha =
        std::max(0.0, std::min(1.0, TAG_POSE_PRIOR_STATE_CORRECTION_ALPHA));
    const double rotation_alpha =
        std::max(0.0, std::min(1.0, TAG_POSE_PRIOR_STATE_CORRECTION_ROTATION_ALPHA));
    if (position_alpha <= 0.0 && rotation_alpha <= 0.0)
        return;

    int corrected = 0;
    int skipped_no_prior = 0;
    int skipped_gate = 0;
    double max_position_step = 0.0;
    double sum_position_step = 0.0;
    double max_rotation_step = 0.0;
    double sum_rotation_step = 0.0;

    const Eigen::Quaterniond q_vio_map(map_R_vio.transpose());
    for (int frame = first_frame; frame <= capped_frame; ++frame)
    {
        bool has_best = false;
        double best_error = std::numeric_limits<double>::infinity();
        TagPosePriorMeasurement best_measurement;
        for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
        {
            TagPosePriorMeasurement adjusted_measurement;
            TagPosePriorConfidenceStats stats;
            if (!prepareTagPosePriorForFactor(frame, measurement,
                                              adjusted_measurement, stats))
                continue;
            if (std::isfinite(stats.translation_error) &&
                stats.translation_error < best_error)
            {
                best_error = stats.translation_error;
                best_measurement = adjusted_measurement;
                has_best = true;
            }
        }

        if (!has_best)
        {
            ++skipped_no_prior;
            continue;
        }

        const Eigen::Vector3d target_position =
            map_R_vio.transpose() *
            (tagPosePriorBodyPosition(best_measurement) - map_t_vio);
        if (!target_position.allFinite())
        {
            ++skipped_no_prior;
            continue;
        }
        const Eigen::Vector3d position_delta = target_position - Ps[frame];
        const double position_step = position_delta.norm();
        if (TAG_POSE_PRIOR_STATE_CORRECTION_MAX_TRANSLATION_STEP > 0.0 &&
            position_step > TAG_POSE_PRIOR_STATE_CORRECTION_MAX_TRANSLATION_STEP)
        {
            ++skipped_gate;
            continue;
        }

        if (position_alpha > 0.0)
        {
            const Eigen::Vector3d applied = position_alpha * position_delta;
            Ps[frame] += applied;
            max_position_step = std::max(max_position_step, applied.norm());
            sum_position_step += applied.norm();
        }

        if (rotation_alpha > 0.0 &&
            best_measurement.orientation.coeffs().allFinite())
        {
            Eigen::Quaterniond current(Rs[frame]);
            const Eigen::Quaterniond target =
                (q_vio_map * best_measurement.orientation).normalized();
            const double rotation_step =
                quaternionLog(current.conjugate() * target).norm();
            if (TAG_POSE_PRIOR_STATE_CORRECTION_MAX_ROTATION_STEP <= 0.0 ||
                rotation_step <= TAG_POSE_PRIOR_STATE_CORRECTION_MAX_ROTATION_STEP)
            {
                Rs[frame] =
                    current.slerp(rotation_alpha, target).normalized().toRotationMatrix();
                const double applied_rotation_step = rotation_alpha * rotation_step;
                max_rotation_step =
                    std::max(max_rotation_step, applied_rotation_step);
                sum_rotation_step += applied_rotation_step;
            }
        }

        ++corrected;
    }

    if (corrected > 0)
    {
        ROS_INFO_THROTTLE(2.0,
                          "Tag pose prior state correction: scope=%s corrected=%d "
                          "skipped_no_prior=%d skipped_gate=%d alpha=%.3f "
                          "rot_alpha=%.3f mean_step=%.4fm max_step=%.4fm "
                          "mean_rot=%.3fdeg max_rot=%.3fdeg",
                          TAG_POSE_PRIOR_STATE_CORRECTION_SCOPE.c_str(),
                          corrected, skipped_no_prior, skipped_gate,
                          position_alpha, rotation_alpha,
                          sum_position_step / static_cast<double>(corrected),
                          max_position_step,
                          sum_rotation_step / static_cast<double>(corrected) *
                              180.0 / M_PI,
                          max_rotation_step * 180.0 / M_PI);
    }
}

void Estimator::addTagPosePriorRelativeFactors(ceres::Problem &problem,
                                               ceres::LossFunction *loss_function,
                                               int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_RELATIVE_ENABLE || !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    Eigen::Vector3d previous_position = Eigen::Vector3d::Zero();
    double previous_timestamp = 0.0;
    int previous_frame = -1;
    int added = 0;
    int skipped_gap = 0;

    const Eigen::Vector3d sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_RELATIVE_POSITION_SIGMA);
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        if (!representativeTagPosePriorPosition(frame, position, timestamp))
            continue;

        if (previous_frame >= 0)
        {
            const double dt = timestamp - previous_timestamp;
            if (dt > 0.0 && dt <= TAG_POSE_PRIOR_RELATIVE_MAX_DT)
            {
                const Eigen::Vector3d relative_vio =
                    map_R_vio.transpose() * (position - previous_position);
                ceres::CostFunction *factor =
                    new TagRelativePositionFactor(relative_vio, sigma);
                problem.AddResidualBlock(factor, loss_function,
                                         para_Pose[previous_frame],
                                         para_Pose[frame]);
                ++added;
            }
            else
            {
                ++skipped_gap;
            }
        }
        previous_position = position;
        previous_timestamp = timestamp;
        previous_frame = frame;
    }

    ROS_INFO_THROTTLE(2.0,
                      "Tag pose prior relative factors: added=%d skipped_gap=%d "
                      "max_dt=%.3fs sigma=%.6fm",
                      added, skipped_gap, TAG_POSE_PRIOR_RELATIVE_MAX_DT,
                      TAG_POSE_PRIOR_RELATIVE_POSITION_SIGMA);
}

void Estimator::addTagPosePriorFusionPositionFactors(
    ceres::Problem &problem, ceres::LossFunction *loss_function,
    int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_FUSION_POSITION_ENABLE ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    const Eigen::Vector3d vio_sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_FUSION_POSITION_VIO_SIGMA);
    const Eigen::Vector3d relative_sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_SIGMA);
    const Eigen::Vector3d anchor_sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_FUSION_POSITION_ANCHOR_SIGMA);
    const bool add_vio_anchor =
        TAG_POSE_PRIOR_FUSION_POSITION_VIO_ANCHOR_ENABLE != 0 &&
        TAG_POSE_PRIOR_FUSION_POSITION_VIO_SIGMA > 0.0;
    const bool add_anchor =
        TAG_POSE_PRIOR_FUSION_POSITION_ANCHOR_SIGMA > 0.0;
    const bool add_relative =
        TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_SIGMA > 0.0;

    int anchor_factors = 0;
    int tag_factors = 0;
    int vio_factors = 0;
    int relative_factors = 0;
    int skipped_no_prior = 0;
    int skipped_relative_gap = 0;
    int skipped_relative_jump = 0;
    double max_relative_step = 0.0;
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        if (frame == 0 && add_anchor)
        {
            const Eigen::Vector3d anchor_position(
                para_TagFusionPosition[frame][0],
                para_TagFusionPosition[frame][1],
                para_TagFusionPosition[frame][2]);
            if (anchor_position.allFinite() &&
                anchor_position.squaredNorm() > 1e-18)
            {
                ceres::CostFunction *anchor_factor =
                    new TagFusionMapPositionFactor(anchor_position,
                                                   anchor_sigma);
                problem.AddResidualBlock(anchor_factor, loss_function,
                                         para_TagFusionPosition[frame]);
                ++anchor_factors;
            }
        }

        const Eigen::Vector3d vio_position(
            para_Pose[frame][0], para_Pose[frame][1], para_Pose[frame][2]);
        const Eigen::Vector3d vio_map_position =
            map_R_vio * vio_position + map_t_vio;
        if (add_vio_anchor && vio_map_position.allFinite())
        {
            ceres::CostFunction *vio_factor =
                new TagFusionMapPositionFactor(vio_map_position, vio_sigma);
            problem.AddResidualBlock(vio_factor, loss_function,
                                     para_TagFusionPosition[frame]);
            ++vio_factors;
        }

        Eigen::Vector3d tag_position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        double sigma_scale = 1.0;
        if (!fusionCorrectionPriorPosition(frame, tag_position, timestamp,
                                           sigma_scale))
        {
            ++skipped_no_prior;
        }
        else if (tag_position.allFinite())
        {
            ceres::CostFunction *tag_factor =
                new TagFusionMapPositionFactor(
                    tag_position,
                    Eigen::Vector3d::Constant(
                        TAG_POSE_PRIOR_FUSION_POSITION_TAG_SIGMA *
                        sigma_scale));
            problem.AddResidualBlock(tag_factor, loss_function,
                                     para_TagFusionPosition[frame]);
            ++tag_factors;
        }
        else
        {
            ++skipped_no_prior;
        }

        if (frame > 0)
        {
            const double dt = Headers[frame] - Headers[frame - 1];
            if (add_relative && dt > 0.0 &&
                dt <= TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_DT)
            {
                const Eigen::Vector3d previous_vio(
                    para_Pose[frame - 1][0], para_Pose[frame - 1][1],
                    para_Pose[frame - 1][2]);
                const Eigen::Vector3d relative_position =
                    map_R_vio * (vio_position - previous_vio);
                if (relative_position.allFinite())
                {
                    const double relative_step = relative_position.norm();
                    max_relative_step =
                        std::max(max_relative_step, relative_step);
                    if (TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_STEP >
                            0.0 &&
                        relative_step >
                            TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_STEP)
                    {
                        ++skipped_relative_jump;
                        continue;
                    }
                    ceres::CostFunction *relative_factor =
                        new TagFusionMapRelativePositionFactor(
                            relative_position, relative_sigma);
                    problem.AddResidualBlock(
                        relative_factor, loss_function,
                        para_TagFusionPosition[frame - 1],
                        para_TagFusionPosition[frame]);
                    ++relative_factors;
                }
            }
            else
            {
                ++skipped_relative_gap;
            }
        }
    }

    ROS_INFO_THROTTLE(
        2.0,
        "Tag fusion position factors: anchor=%d tag=%d vio=%d relative=%d "
        "skipped_no_prior=%d skipped_relative_gap=%d "
        "skipped_relative_jump=%d vio_anchor=%d "
        "sigma=%.6fm/%.6fm/%.3fm/%.6fm rel_dt=%.3fs "
        "rel_step=%.3fm max_rel=%.3fm",
        anchor_factors, tag_factors, vio_factors, relative_factors, skipped_no_prior,
        skipped_relative_gap, skipped_relative_jump,
        add_vio_anchor ? 1 : 0,
        TAG_POSE_PRIOR_FUSION_POSITION_TAG_SIGMA,
        TAG_POSE_PRIOR_FUSION_POSITION_ANCHOR_SIGMA,
        TAG_POSE_PRIOR_FUSION_POSITION_VIO_SIGMA,
        TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_SIGMA,
        TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_DT,
        TAG_POSE_PRIOR_FUSION_POSITION_RELATIVE_MAX_STEP,
        max_relative_step);
}

void Estimator::addTagPosePriorFusionCorrectionFactors(
    ceres::Problem &problem, ceres::LossFunction *loss_function,
    int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_FUSION_CORRECTION_ENABLE ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    const Eigen::Vector3d zero_sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_FUSION_CORRECTION_ZERO_SIGMA);
    const Eigen::Vector3d smooth_sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_SIGMA);
    const bool velocity_correction =
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ENABLE != 0;
    const Eigen::Vector3d velocity_position_sigma = Eigen::Vector3d::Constant(
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_POSITION_SIGMA);
    const Eigen::Vector3d velocity_sigma = Eigen::Vector3d::Constant(
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_SIGMA);
    const Eigen::Vector3d velocity_zero_sigma = Eigen::Vector3d::Constant(
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ZERO_SIGMA);

    int tag_factors = 0;
    int zero_factors = 0;
    int smooth_factors = 0;
    int velocity_zero_factors = 0;
    int motion_factors = 0;
    int skipped_motion_gap = 0;
    int skipped_no_prior = 0;
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        ceres::CostFunction *zero_factor =
            new TagCorrectionPriorFactor(zero_sigma);
        problem.AddResidualBlock(zero_factor, loss_function,
                                 para_TagCorrection[frame]);
        ++zero_factors;
        if (velocity_correction)
        {
            ceres::CostFunction *velocity_zero_factor =
                new TagCorrectionPriorFactor(velocity_zero_sigma);
            problem.AddResidualBlock(velocity_zero_factor, loss_function,
                                     para_TagCorrectionVelocity[frame]);
            ++velocity_zero_factors;
        }

        Eigen::Vector3d tag_position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        double sigma_scale = 1.0;
        if (!fusionCorrectionPriorPosition(frame, tag_position, timestamp,
                                           sigma_scale))
        {
            ++skipped_no_prior;
        }
        else
        {
            const Eigen::Vector3d target_vio_position =
                map_R_vio.transpose() * (tag_position - map_t_vio);
            if (target_vio_position.allFinite())
            {
                ceres::CostFunction *tag_factor =
                    new TagFusionPositionFactor(
                        target_vio_position,
                        Eigen::Vector3d::Constant(
                            TAG_POSE_PRIOR_FUSION_CORRECTION_TAG_SIGMA *
                            sigma_scale));
                problem.AddResidualBlock(tag_factor, loss_function,
                                         para_Pose[frame],
                                         para_TagCorrection[frame]);
                ++tag_factors;
            }
            else
            {
                ++skipped_no_prior;
            }
        }

        if (frame > 0)
        {
            const double dt = Headers[frame] - Headers[frame - 1];
            if (velocity_correction)
            {
                if (dt > 0.0 &&
                    dt <= TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_DT)
                {
                    ceres::CostFunction *motion_factor =
                        new TagCorrectionMotionFactor(
                            dt, velocity_position_sigma, velocity_sigma);
                    problem.AddResidualBlock(
                        motion_factor, loss_function,
                        para_TagCorrection[frame - 1],
                        para_TagCorrectionVelocity[frame - 1],
                        para_TagCorrection[frame],
                        para_TagCorrectionVelocity[frame]);
                    ++motion_factors;
                }
                else
                {
                    ++skipped_motion_gap;
                }
            }
            else if (dt > 0.0 &&
                     dt <= TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_MAX_DT)
            {
                ceres::CostFunction *smooth_factor =
                    new TagCorrectionSmoothFactor(smooth_sigma);
                problem.AddResidualBlock(smooth_factor, loss_function,
                                         para_TagCorrection[frame - 1],
                                         para_TagCorrection[frame]);
                ++smooth_factors;
            }
        }
    }

    ROS_INFO_THROTTLE(
        2.0,
        "Tag fusion correction factors: tag=%d zero=%d smooth=%d "
        "velocity_zero=%d motion=%d skipped_motion_gap=%d "
        "skipped_no_prior=%d replace_abs=%d sigma=%.6fm zero=%.3fm "
        "smooth=%.6fm smooth_dt=%.3fs velocity_enable=%d "
        "velocity_dt=%.3fs velocity_sigma=%.6fm/%.6fmps "
        "velocity_zero=%.6fmps",
        tag_factors, zero_factors, smooth_factors, velocity_zero_factors,
        motion_factors, skipped_motion_gap, skipped_no_prior,
        TAG_POSE_PRIOR_FUSION_CORRECTION_REPLACE_ABSOLUTE_ENABLE,
        TAG_POSE_PRIOR_FUSION_CORRECTION_TAG_SIGMA,
        TAG_POSE_PRIOR_FUSION_CORRECTION_ZERO_SIGMA,
        TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_SIGMA,
        TAG_POSE_PRIOR_FUSION_CORRECTION_SMOOTH_MAX_DT,
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ENABLE,
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_MAX_DT,
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_POSITION_SIGMA,
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_SIGMA,
        TAG_POSE_PRIOR_FUSION_CORRECTION_VELOCITY_ZERO_SIGMA);
}

void Estimator::addTagPosePriorMotionFactors(ceres::Problem &problem,
                                             ceres::LossFunction *loss_function,
                                             int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_MOTION_ENABLE || !USE_IMU ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    Eigen::Vector3d previous_position = Eigen::Vector3d::Zero();
    double previous_timestamp = 0.0;
    double previous_sigma_scale = 1.0;
    int previous_frame = -1;
    int added = 0;
    int skipped_gap = 0;

    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        double sigma_scale = 1.0;
        if (!representativePreparedTagPosePriorPosition(frame, position,
                                                        timestamp,
                                                        sigma_scale))
            continue;

        if (previous_frame >= 0)
        {
            const double dt = timestamp - previous_timestamp;
            if (dt > 0.0 && dt <= TAG_POSE_PRIOR_MOTION_MAX_DT)
            {
                const double pair_sigma_scale =
                    std::max(previous_sigma_scale, sigma_scale);
                const Eigen::Vector3d relative_vio =
                    map_R_vio.transpose() * (position - previous_position);
                ceres::CostFunction *factor =
                    new TagMotionPriorFactor(
                        relative_vio, dt,
                        Eigen::Vector3d::Constant(
                            TAG_POSE_PRIOR_MOTION_POSITION_SIGMA *
                            pair_sigma_scale),
                        Eigen::Vector3d::Constant(
                            TAG_POSE_PRIOR_MOTION_VELOCITY_SIGMA *
                            pair_sigma_scale));
                problem.AddResidualBlock(factor, loss_function,
                                         para_Pose[previous_frame],
                                         para_SpeedBias[previous_frame],
                                         para_Pose[frame],
                                         para_SpeedBias[frame]);
                ++added;
            }
            else
            {
                ++skipped_gap;
            }
        }
        previous_position = position;
        previous_timestamp = timestamp;
        previous_sigma_scale = sigma_scale;
        previous_frame = frame;
    }

    ROS_INFO_THROTTLE(2.0,
                      "Tag pose prior motion factors: added=%d skipped_gap=%d "
                      "max_dt=%.3fs sigma=%.6fm/%.6fmps",
                      added, skipped_gap, TAG_POSE_PRIOR_MOTION_MAX_DT,
                      TAG_POSE_PRIOR_MOTION_POSITION_SIGMA,
                      TAG_POSE_PRIOR_MOTION_VELOCITY_SIGMA);
}

void Estimator::addTagPosePriorVelocityFactors(ceres::Problem &problem,
                                               ceres::LossFunction *loss_function,
                                               int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_VELOCITY_ENABLE || !USE_IMU ||
        !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    Eigen::Vector3d previous_position = Eigen::Vector3d::Zero();
    double previous_timestamp = 0.0;
    int previous_frame = -1;
    int added = 0;
    int skipped_gap = 0;

    const Eigen::Vector3d sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_VELOCITY_SIGMA);
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        if (!representativeTagPosePriorPosition(frame, position, timestamp))
            continue;

        if (previous_frame >= 0)
        {
            const double dt = timestamp - previous_timestamp;
            if (dt > 0.0 && dt <= TAG_POSE_PRIOR_VELOCITY_MAX_DT)
            {
                const Eigen::Vector3d velocity_vio =
                    map_R_vio.transpose() * ((position - previous_position) / dt);
                ceres::CostFunction *factor_i =
                    new TagVelocityPriorFactor(velocity_vio, sigma);
                ceres::CostFunction *factor_j =
                    new TagVelocityPriorFactor(velocity_vio, sigma);
                problem.AddResidualBlock(factor_i, loss_function,
                                         para_SpeedBias[previous_frame]);
                problem.AddResidualBlock(factor_j, loss_function,
                                         para_SpeedBias[frame]);
                added += 2;
            }
            else
            {
                ++skipped_gap;
            }
        }
        previous_position = position;
        previous_timestamp = timestamp;
        previous_frame = frame;
    }

    ROS_INFO_THROTTLE(2.0,
                      "Tag pose prior velocity factors: added=%d skipped_gap=%d "
                      "max_dt=%.3fs sigma=%.6fmps",
                      added, skipped_gap, TAG_POSE_PRIOR_VELOCITY_MAX_DT,
                      TAG_POSE_PRIOR_VELOCITY_SIGMA);
}

void Estimator::addTagPosePriorCarryFactors(ceres::Problem &problem,
                                            ceres::LossFunction *loss_function,
                                            int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_CARRY_ENABLE || !map_alignment_initialized)
        return;

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    const Eigen::Vector3d sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_CARRY_POSITION_SIGMA);

    int anchor_frame = -1;
    double anchor_header = 0.0;
    int added = 0;
    int skipped_no_anchor = 0;
    int skipped_gap = 0;
    int skipped_bad_delta = 0;

    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        if (Headers[frame] <= 0.0)
            continue;

        Eigen::Vector3d prior_position = Eigen::Vector3d::Zero();
        double prior_timestamp = 0.0;
        if (representativeTagPosePriorPosition(frame, prior_position,
                                               prior_timestamp))
        {
            anchor_frame = frame;
            anchor_header = Headers[frame];
            continue;
        }

        if (anchor_frame < 0)
        {
            ++skipped_no_anchor;
            continue;
        }

        const double dt = Headers[frame] - anchor_header;
        if (dt <= 1e-9 || dt > TAG_POSE_PRIOR_CARRY_MAX_GAP)
        {
            ++skipped_gap;
            continue;
        }

        const Eigen::Vector3d relative_vio = Ps[frame] - Ps[anchor_frame];
        if (!relative_vio.allFinite())
        {
            ++skipped_bad_delta;
            continue;
        }

        ceres::CostFunction *factor =
            new TagRelativePositionFactor(relative_vio, sigma);
        problem.AddResidualBlock(factor, loss_function,
                                 para_Pose[anchor_frame], para_Pose[frame]);
        ++added;
    }

    ROS_INFO_THROTTLE(2.0,
                      "Tag pose prior carry factors: added=%d "
                      "skipped_no_anchor=%d skipped_gap=%d "
                      "skipped_bad_delta=%d max_gap=%.3fs sigma=%.6fm",
                      added, skipped_no_anchor, skipped_gap, skipped_bad_delta,
                      TAG_POSE_PRIOR_CARRY_MAX_GAP,
                      TAG_POSE_PRIOR_CARRY_POSITION_SIGMA);
}

void Estimator::addTagPosePriorBridgeFactors(ceres::Problem &problem,
                                             ceres::LossFunction *loss_function,
                                             int max_frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_BRIDGE_ENABLE || !map_alignment_initialized)
        return;

    struct Anchor
    {
        int frame = -1;
        double timestamp = 0.0;
    };

    const int capped_frame = std::max(0, std::min(max_frame, WINDOW_SIZE));
    std::vector<Anchor> anchors;
    anchors.reserve(capped_frame + 1);
    for (int frame = 0; frame <= capped_frame; ++frame)
    {
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        double timestamp = 0.0;
        if (!representativeTagPosePriorPosition(frame, position, timestamp))
            continue;
        Anchor anchor;
        anchor.frame = frame;
        anchor.timestamp = timestamp;
        anchors.push_back(anchor);
    }

    int added = 0;
    int skipped_gap = 0;
    int skipped_no_mid = 0;
    const Eigen::Vector3d sigma =
        Eigen::Vector3d::Constant(TAG_POSE_PRIOR_BRIDGE_POSITION_SIGMA);

    for (size_t i = 1; i < anchors.size(); ++i)
    {
        const Anchor &left = anchors[i - 1];
        const Anchor &right = anchors[i];
        if (right.frame <= left.frame + 1)
            continue;
        const double dt = right.timestamp - left.timestamp;
        if (dt <= 1e-9 || dt > TAG_POSE_PRIOR_BRIDGE_MAX_GAP)
        {
            ++skipped_gap;
            continue;
        }

        int mids_in_gap = 0;
        for (int frame = left.frame + 1; frame < right.frame; ++frame)
        {
            if (Headers[frame] <= 0.0)
                continue;
            Eigen::Vector3d unused_position = Eigen::Vector3d::Zero();
            double unused_timestamp = 0.0;
            if (representativeTagPosePriorPosition(frame, unused_position,
                                                   unused_timestamp))
                continue;

            const double beta =
                (Headers[frame] - Headers[left.frame]) /
                std::max(1e-9, Headers[right.frame] - Headers[left.frame]);
            if (beta <= 0.0 || beta >= 1.0)
                continue;

            const Eigen::Vector3d linear_position =
                (1.0 - beta) * Ps[left.frame] + beta * Ps[right.frame];
            const Eigen::Vector3d shape_offset =
                TAG_POSE_PRIOR_BRIDGE_SHAPE_WEIGHT *
                (Ps[frame] - linear_position);
            if (!shape_offset.allFinite())
                continue;

            ceres::CostFunction *factor =
                new TagPoseBridgeFactor(beta, shape_offset, sigma);
            problem.AddResidualBlock(factor, loss_function,
                                     para_Pose[left.frame], para_Pose[frame],
                                     para_Pose[right.frame]);
            ++added;
            ++mids_in_gap;
        }
        if (mids_in_gap == 0)
            ++skipped_no_mid;
    }

    ROS_INFO_THROTTLE(2.0,
                      "Tag pose prior bridge factors: anchors=%zu added=%d "
                      "skipped_gap=%d skipped_no_mid=%d max_gap=%.3fs "
                      "sigma=%.6fm shape_weight=%.3f",
                      anchors.size(), added, skipped_gap, skipped_no_mid,
                      TAG_POSE_PRIOR_BRIDGE_MAX_GAP,
                      TAG_POSE_PRIOR_BRIDGE_POSITION_SIGMA,
                      TAG_POSE_PRIOR_BRIDGE_SHAPE_WEIGHT);
}

void Estimator::applyTagPosePriorOutputCorrection(int frame)
{
    if (!ENABLE_TAGS || !TAG_POSE_PRIOR_ENABLE ||
        !TAG_POSE_PRIOR_OUTPUT_CORRECTION_ENABLE ||
        frame < 0 || frame > WINDOW_SIZE)
        return;

    const TagPosePriorMeasurement *selected_measurement = nullptr;
    for (const TagPosePriorMeasurement &measurement : tag_pose_priors[frame])
    {
        if (measurement.valid)
            selected_measurement = &measurement;
    }
    if (!selected_measurement)
        return;

    const Eigen::Matrix3d target_R =
        selected_measurement->orientation.toRotationMatrix() * Rs[frame].transpose();
    const Eigen::Vector3d target_t =
        tagPosePriorBodyPosition(*selected_measurement) - target_R * Ps[frame];

    if (TAG_POSE_PRIOR_OUTPUT_CORRECTION_MAX_MAP_JUMP > 0.0 &&
        tag_output_correction_reference_initialized)
    {
        const double map_jump =
            (target_t - tag_output_correction_reference_t_vio).norm();
        const double map_rotation_jump =
            quaternionLog(Eigen::Quaterniond(
                              tag_output_correction_reference_R_vio.transpose() *
                              target_R))
                .norm();
        if (map_jump > TAG_POSE_PRIOR_OUTPUT_CORRECTION_MAX_MAP_JUMP ||
            map_rotation_jump > TAG_POSE_PRIOR_MAX_ROTATION_ERROR)
        {
            ROS_INFO_THROTTLE(2.0,
                              "Tag pose prior output correction skipped by map-jump gate: "
                              "jump=%.3fm/%.3fdeg gate=%.3fm/%.3fdeg",
                              map_jump, map_rotation_jump * 180.0 / M_PI,
                              TAG_POSE_PRIOR_OUTPUT_CORRECTION_MAX_MAP_JUMP,
                              TAG_POSE_PRIOR_MAX_ROTATION_ERROR * 180.0 / M_PI);
            return;
        }
    }
    else
    {
        double translation_error = 0.0;
        double rotation_error = 0.0;
        if (map_alignment_initialized &&
            !tagPosePriorPassesGate(frame, *selected_measurement,
                                    translation_error, rotation_error))
        {
            ROS_INFO_THROTTLE(2.0,
                              "Tag pose prior output correction skipped by gate: "
                              "err=%.3fm/%.3fdeg gate=%.3fm/%.3fdeg",
                              translation_error, rotation_error * 180.0 / M_PI,
                              TAG_POSE_PRIOR_MAX_TRANSLATION_ERROR,
                              TAG_POSE_PRIOR_MAX_ROTATION_ERROR * 180.0 / M_PI);
            return;
        }
    }

    const double alpha = std::max(0.0, std::min(1.0, TAG_POSE_PRIOR_OUTPUT_CORRECTION_ALPHA));
    if (!map_alignment_initialized || alpha >= 0.999)
    {
        map_R_vio = target_R;
        map_t_vio = target_t;
    }
    else
    {
        const Eigen::Quaterniond current_q(map_R_vio);
        const Eigen::Quaterniond target_q(target_R);
        map_R_vio = current_q.slerp(alpha, target_q).normalized().toRotationMatrix();
        map_t_vio = (1.0 - alpha) * map_t_vio + alpha * target_t;
    }
    poseToArray(map_t_vio, map_R_vio, para_MapToVio);
    map_alignment_initialized = true;

    const double reference_alpha = std::max(
        0.0, std::min(1.0, TAG_POSE_PRIOR_OUTPUT_CORRECTION_REFERENCE_ALPHA));
    if (!tag_output_correction_reference_initialized)
    {
        tag_output_correction_reference_R_vio = target_R;
        tag_output_correction_reference_t_vio = target_t;
        tag_output_correction_reference_initialized = true;
    }
    else
    {
        const Eigen::Quaterniond reference_q(tag_output_correction_reference_R_vio);
        const Eigen::Quaterniond target_q(target_R);
        tag_output_correction_reference_R_vio =
            reference_q.slerp(reference_alpha, target_q).normalized().toRotationMatrix();
        tag_output_correction_reference_t_vio =
            (1.0 - reference_alpha) * tag_output_correction_reference_t_vio +
            reference_alpha * target_t;
    }

    const Eigen::Quaterniond corrected_orientation(map_R_vio * Rs[frame]);
    const Eigen::Vector3d corrected_position =
        map_t_vio + map_R_vio * Ps[frame] +
        corrected_orientation * TAG_POSE_PRIOR_BODY_TRANSLATION;
    const double corrected_translation_error =
        (corrected_position - selected_measurement->position).norm();
    const double corrected_rotation_error =
        quaternionLog(selected_measurement->orientation.conjugate() *
                      corrected_orientation).norm();
    ROS_INFO_THROTTLE(2.0,
                      "Applied tag pose prior output correction at %.6f frame=%d "
                      "alpha=%.3f corrected_err=%.4fm/%.3fdeg",
                      selected_measurement->timestamp, frame, alpha,
                      corrected_translation_error,
                      corrected_rotation_error * 180.0 / M_PI);
}

void Estimator::rejectTagOutliers()
{
    if (!ENABLE_TAGS || !map_alignment_initialized)
        return;
    int checked_count = 0;
    int rejected_count = 0;
    for (int frame = 0; frame <= frame_count; ++frame)
    {
        for (TagObservation &observation : tag_observations[frame])
        {
            TagState *tag = tag_map.find(observation.id);
            if (!tag || !observation.valid)
                continue;
            const double *blocks[] = {para_Pose[frame], para_Ex_Pose[observation.camera_index],
                                      para_MapToVio, tag->parameters.data()};
            const double rms = tagObservationResidualRms(observation, *tag, blocks);
            ++checked_count;
            if (!std::isfinite(rms) || rms > TAG_OUTLIER_ANGLE)
            {
                observation.valid = false;
                ++rejected_count;
                ROS_WARN("Rejected tag %d observation at %.6f (angular RMS %.3f deg)",
                         observation.id, observation.timestamp, rms * 180.0 / M_PI);
            }
        }
    }
    ROS_INFO_THROTTLE(2.0, "Tag outlier scan: checked=%d newly_rejected=%d gate=%.3fdeg",
                      checked_count, rejected_count, TAG_OUTLIER_ANGLE * 180.0 / M_PI);
}

bool Estimator::saveTagMap()
{
    if (!ENABLE_TAGS || tag_map.empty())
        return false;
    std::lock_guard<std::mutex> lock(tag_map_mutex);
    const bool saved = tag_map.save(TAG_MAP_OUTPUT);
    if (saved)
        ROS_INFO("Saved refined tag map to %s", TAG_MAP_OUTPUT.c_str());
    return saved;
}
