/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *
 * Author: Qin Tong (qintonguav@gmail.com), Xu Hao (xuhao3e8@gmail.com)
 *******************************************************/

#include "feature_tracker.h"
#include "../estimator/estimator.h"
#include "fisheye_undist.hpp"

#include <algorithm>
#include <cmath>


namespace FeatureTracker {

namespace {
bool maskAllowsPoint(const cv::Mat &mask, const cv::Point2f &point)
{
    if (mask.empty())
        return true;
    const int x = cvRound(point.x);
    const int y = cvRound(point.y);
    if (x < 0 || y < 0 || x >= mask.cols || y >= mask.rows)
        return false;
    return mask.at<uchar>(y, x) > 0;
}

bool hasNearbyPoint(const vector<cv::Point2f> &points,
                    const cv::Point2f &candidate,
                    double min_distance)
{
    const double min_distance2 = min_distance * min_distance;
    for (const auto &point : points)
    {
        const double dx = point.x - candidate.x;
        const double dy = point.y - candidate.y;
        if (dx * dx + dy * dy < min_distance2)
            return true;
    }
    return false;
}

int cellIndexForPoint(const cv::Point2f &point, const cv::Size &size,
                      int plane_cols, int plane_rows)
{
    if (size.width <= 0 || size.height <= 0)
        return 0;
    const int col = std::min(plane_cols - 1,
                             std::max(0, static_cast<int>(
                                               point.x * plane_cols / size.width)));
    const int row = std::min(plane_rows - 1,
                             std::max(0, static_cast<int>(
                                               point.y * plane_rows / size.height)));
    return row * plane_cols + col;
}

struct LinePlaneCandidate
{
    cv::Point2f point;
    float score;
};

struct StructuralSegment
{
    cv::Point2f a;
    cv::Point2f b;
    double length;
};

double cross2d(const cv::Point2f &a, const cv::Point2f &b)
{
    return static_cast<double>(a.x) * b.y - static_cast<double>(a.y) * b.x;
}

bool lineIntersectionNearSegments(const StructuralSegment &first,
                                  const StructuralSegment &second,
                                  const cv::Size &size,
                                  double min_angle_deg,
                                  double extension_px,
                                  cv::Point2f &intersection)
{
    const cv::Point2f r = first.b - first.a;
    const cv::Point2f s = second.b - second.a;
    const double r_norm = first.length;
    const double s_norm = second.length;
    if (r_norm <= 1e-6 || s_norm <= 1e-6)
        return false;

    const double denom = cross2d(r, s);
    const double sin_angle = std::abs(denom) / (r_norm * s_norm);
    const double min_sin = std::sin(min_angle_deg * CV_PI / 180.0);
    if (sin_angle < min_sin || std::abs(denom) < 1e-6)
        return false;

    const cv::Point2f q_minus_p = second.a - first.a;
    const double t = cross2d(q_minus_p, s) / denom;
    const double u = cross2d(q_minus_p, r) / denom;
    const double first_extension = extension_px / r_norm;
    const double second_extension = extension_px / s_norm;
    if (t < -first_extension || t > 1.0 + first_extension ||
        u < -second_extension || u > 1.0 + second_extension)
        return false;

    intersection = first.a + static_cast<float>(t) * r;
    return intersection.x >= 1.0f && intersection.y >= 1.0f &&
           intersection.x < static_cast<float>(size.width - 1) &&
           intersection.y < static_cast<float>(size.height - 1);
}

vector<cv::Vec4f> detectStructuralLineSegments(const cv::Mat &gray)
{
    vector<cv::Vec4f> lines;
    static bool lsd_runtime_available = true;
    if (lsd_runtime_available)
    {
        try
        {
            cv::Ptr<cv::LineSegmentDetector> detector =
                cv::createLineSegmentDetector(cv::LSD_REFINE_STD);
            if (detector)
                detector->detect(gray, lines);
        }
        catch (const cv::Exception &)
        {
            lsd_runtime_available = false;
            lines.clear();
        }
    }
    if (!lines.empty())
        return lines;

    cv::Mat blurred;
    cv::GaussianBlur(gray, blurred, cv::Size(3, 3), 0.0);
    cv::Mat edges;
    cv::Canny(blurred, edges, 50.0, 150.0, 3);

    vector<cv::Vec4i> hough_lines;
    const int hough_threshold = std::max(10, cvRound(LINE_PLANE_MIN_LENGTH_PX * 0.45));
    const double max_gap = std::max(6.0, LINE_PLANE_SAMPLE_STEP_PX * 0.6);
    cv::HoughLinesP(
        edges, hough_lines, 1.0, CV_PI / 180.0,
        hough_threshold, LINE_PLANE_MIN_LENGTH_PX, max_gap);
    lines.reserve(hough_lines.size());
    for (const auto &line : hough_lines)
    {
        lines.emplace_back(
            static_cast<float>(line[0]), static_cast<float>(line[1]),
            static_cast<float>(line[2]), static_cast<float>(line[3]));
    }
    return lines;
}
}


void reduceVector(vector<cv::Point2f> &v, vector<uchar> status)
{
    int j = 0;
    for (int i = 0; i < int(v.size()); i++)
        if (status[i])
            v[j++] = v[i];
    v.resize(j);
}

void reduceVector(vector<int> &v, vector<uchar> status)
{
    int j = 0;
    for (int i = 0; i < int(v.size()); i++)
        if (status[i])
            v[j++] = v[i];
    v.resize(j);
}





double distance(cv::Point2f &pt1, cv::Point2f &pt2)
{
    //printf("pt1: %f %f pt2: %f %f\n", pt1.x, pt1.y, pt2.x, pt2.y);
    double dx = pt1.x - pt2.x;
    double dy = pt1.y - pt2.y;
    return sqrt(dx * dx + dy * dy);
}



std::vector<cv::Point2f> detect_orb_by_region(cv::InputArray _img, cv::InputArray _mask, int features, int cols, int rows) {
    int small_width = _img.cols() / cols;
    int small_height = _img.rows() / rows;
    
    auto _orb = cv::ORB::create(10);
    std::vector<cv::Point2f> ret;
    for (int i = 0; i < cols; i ++) {
        for (int j = 0; j < rows; j ++) {
            std::vector<cv::KeyPoint> kpts;
            cv::Rect roi(small_width*i, small_height*j, small_width, small_height);
            std::cout << "ROI " << roi << "Img " << _img.size() << std::endl;
            _orb->detect(_img.getMat()(roi), kpts, _mask.getMat()(roi));
            printf("Detected %ld features in reigion (%d, %d)\n", kpts.size(), i, j);

            for (auto kp : kpts) {
                kp.pt.x = kp.pt.x + small_width*i;
                kp.pt.y = kp.pt.y + small_width*j;
                ret.push_back(kp.pt);
            }
        }
    }

    return ret;
}


bool inBorder(const cv::Point2f &pt, cv::Size shape)
{
    const int BORDER_SIZE = 1;
    int img_x = cvRound(pt.x);
    int img_y = cvRound(pt.y);
    return BORDER_SIZE <= img_x && img_x < shape.width - BORDER_SIZE && BORDER_SIZE <= img_y && img_y < shape.height - BORDER_SIZE;
}

vector<cv::Point2f> get_predict_pts(vector<int> ids, const vector<cv::Point2f> & cur_pt, const std::map<int, cv::Point2f> & predict) {
    assert(ids.size() == cur_pt.size() && "[get_predict_pts] IDS must same size as cur pt");
    std::vector<cv::Point2f> ret(cur_pt.size());
    for (size_t i = 0; i < ids.size(); i++) {
        if(predict.find(ids[i]) != predict.end()) {
            ret[i] = predict.at(ids[i]);
        } else {
            ret[i] = cur_pt.at(i);
        }
    }
    
    return ret;
}


void detectPoints(cv::InputArray img, cv::InputArray mask, vector<cv::Point2f> & n_pts, vector<cv::Point2f> & cur_pts, int require_pts) {
    int lack_up_top_pts = require_pts - static_cast<int>(cur_pts.size());

    //Add Points Top
    TicToc tic;
    ROS_INFO("Lost %d pts; Require %d will detect %d", lack_up_top_pts, require_pts, lack_up_top_pts > require_pts/4);
    if (lack_up_top_pts > require_pts/4) {
        if(mask.empty())
            cout << "mask is empty " << endl;
        if (mask.type() != CV_8UC1)
            cout << "mask type wrong " << endl;
        
        if (!USE_ORB) {
            cv::Mat d_prevPts;
            cv::goodFeaturesToTrack(img, d_prevPts, lack_up_top_pts, 0.01, MIN_DIST, mask);
            if(!d_prevPts.empty()) {
                n_pts = cv::Mat_<cv::Point2f>(cv::Mat(d_prevPts));
            }
            else {
                n_pts.clear();
            }
        } else {
            if (img.cols() == img.rows()) {
                n_pts = detect_orb_by_region(img, mask, lack_up_top_pts, 4, 4);
            } else {
                n_pts = detect_orb_by_region(img, mask, lack_up_top_pts, 3, 1);
            }
        }

    }
    else {
        n_pts.clear();
    }
#ifdef PERF_OUTPUT
    ROS_INFO("Detected %ld npts %fms", n_pts.size(), tic.toc());
#endif

 }

void balanceLinePlaneFeaturePoints(vector<cv::Point2f> & n_pts,
                    const vector<cv::Point2f> & cur_pts,
                    const cv::Size & img_size,
                    int target_pts,
                    int plane_cols, int plane_rows)
{
    if (!LINE_PLANE_FEATURE_ENABLE || n_pts.empty())
        return;

    plane_cols = std::max(1, plane_cols);
    plane_rows = std::max(1, plane_rows);
    const int target_new_pts =
        std::max(0, target_pts - static_cast<int>(cur_pts.size()));
    if (target_new_pts <= 0)
    {
        n_pts.clear();
        return;
    }
    if (static_cast<int>(n_pts.size()) <= target_new_pts)
        return;

    const double min_distance = std::max(1, LINE_PLANE_MIN_DIST);
    std::vector<std::vector<cv::Point2f>> buckets(plane_cols * plane_rows);
    for (const auto &point : n_pts)
    {
        if (!inBorder(point, img_size))
            continue;
        const int bucket = cellIndexForPoint(point, img_size, plane_cols, plane_rows);
        buckets[bucket].push_back(point);
    }

    std::vector<cv::Point2f> selected;
    selected.reserve(target_new_pts);
    std::vector<cv::Point2f> occupied = cur_pts;
    bool progressed = true;
    for (size_t round = 0; static_cast<int>(selected.size()) < target_new_pts && progressed; ++round)
    {
        progressed = false;
        for (auto &bucket : buckets)
        {
            if (static_cast<int>(selected.size()) >= target_new_pts)
                break;
            if (round >= bucket.size())
                continue;
            const cv::Point2f &point = bucket[round];
            if (hasNearbyPoint(occupied, point, min_distance))
                continue;
            selected.push_back(point);
            occupied.push_back(point);
            progressed = true;
        }
    }

    if (static_cast<int>(selected.size()) < target_new_pts)
    {
        for (const auto &point : n_pts)
        {
            if (static_cast<int>(selected.size()) >= target_new_pts)
                break;
            if (hasNearbyPoint(occupied, point, min_distance))
                continue;
            selected.push_back(point);
            occupied.push_back(point);
        }
    }

    if (!selected.empty())
        n_pts.swap(selected);
}

void appendLinePlaneFeaturePoints(cv::InputArray img, cv::InputArray mask,
                    vector<cv::Point2f> & n_pts,
                    const vector<cv::Point2f> & cur_pts,
                    int max_new_pts, int target_pts,
                    int plane_cols, int plane_rows)
{
    if (!LINE_PLANE_FEATURE_ENABLE || max_new_pts <= 0 || img.empty())
        return;

    plane_cols = std::max(1, plane_cols);
    plane_rows = std::max(1, plane_rows);
    const int target_new_pts =
        std::max(0, target_pts - static_cast<int>(cur_pts.size()));
    if (target_new_pts <= 0)
        return;
    const int min_lack_pts = std::max(
        1, cvRound(static_cast<double>(target_pts) * LINE_PLANE_MIN_LACK_RATIO));
    if (target_new_pts <= min_lack_pts)
        return;
    const int structural_budget = std::min(max_new_pts, target_new_pts);
    if (static_cast<int>(n_pts.size()) > target_new_pts)
        n_pts.resize(target_new_pts);
    const int available_slots =
        std::max(0, target_new_pts - static_cast<int>(n_pts.size()));
    const int replace_capacity =
        std::min(structural_budget, static_cast<int>(n_pts.size()));
    const int append_budget =
        std::min(structural_budget, available_slots + replace_capacity);
    if (append_budget <= 0)
        return;

    cv::Mat gray = img.getMat();
    if (gray.empty())
        return;
    if (gray.channels() == 3)
        cv::cvtColor(gray, gray, cv::COLOR_BGR2GRAY);
    else if (gray.channels() == 4)
        cv::cvtColor(gray, gray, cv::COLOR_BGRA2GRAY);

    cv::Mat usable_mask;
    if (!mask.empty())
    {
        usable_mask = mask.getMat();
        if (usable_mask.type() != CV_8UC1 || usable_mask.size() != gray.size())
            usable_mask.release();
    }

    std::vector<cv::Vec4f> lines = detectStructuralLineSegments(gray);
    if (lines.empty())
        return;

    const double min_line_length = std::max(5.0, LINE_PLANE_MIN_LENGTH_PX);
    const double min_distance = std::max(1, LINE_PLANE_MIN_DIST);

    std::vector<StructuralSegment> structural_segments;
    structural_segments.reserve(lines.size());
    for (const auto &line : lines)
    {
        const cv::Point2f a(line[0], line[1]);
        const cv::Point2f b(line[2], line[3]);
        const double length = cv::norm(a - b);
        if (length < min_line_length)
            continue;
        structural_segments.push_back({a, b, length});
    }
    if (structural_segments.empty())
        return;

    std::sort(structural_segments.begin(), structural_segments.end(),
              [](const StructuralSegment &a, const StructuralSegment &b) {
                  return a.length > b.length;
              });
    if (structural_segments.size() > 80)
        structural_segments.resize(80);

    cv::Mat line_mask = cv::Mat::zeros(gray.size(), CV_8UC1);
    const int support_radius = std::max(2, LINE_PLANE_ENDPOINT_RADIUS_PX);
    for (const auto &segment : structural_segments)
    {
        cv::circle(line_mask, segment.a, support_radius, cv::Scalar(255), -1, cv::LINE_AA);
        cv::circle(line_mask, segment.b, support_radius, cv::Scalar(255), -1, cv::LINE_AA);
    }

    int intersection_count = 0;
    if (LINE_PLANE_INTERSECTION_ENABLE)
    {
        const double extension_px = std::max(10.0, LINE_PLANE_SAMPLE_STEP_PX);
        for (size_t i = 0; i < structural_segments.size(); ++i)
        {
            for (size_t j = i + 1; j < structural_segments.size(); ++j)
            {
                cv::Point2f intersection;
                if (!lineIntersectionNearSegments(structural_segments[i],
                                                  structural_segments[j],
                                                  gray.size(),
                                                  LINE_PLANE_MIN_INTERSECTION_ANGLE_DEG,
                                                  extension_px,
                                                  intersection))
                    continue;
                cv::circle(line_mask, intersection, support_radius,
                           cv::Scalar(255), -1, cv::LINE_AA);
                ++intersection_count;
            }
        }
    }

    if (!usable_mask.empty())
        cv::bitwise_and(line_mask, usable_mask, line_mask);

    std::vector<cv::Point2f> candidates;
    cv::goodFeaturesToTrack(
        gray, candidates, std::max(append_budget * 4, append_budget),
        0.01, min_distance, line_mask);
    if (candidates.empty())
        return;

    std::vector<cv::Point2f> occupied = cur_pts;
    occupied.insert(occupied.end(), n_pts.begin(), n_pts.end());

    std::vector<std::vector<LinePlaneCandidate>> buckets(plane_cols * plane_rows);

    int rank = 0;
    for (const auto &point : candidates)
    {
        if (!inBorder(point, gray.size()) || !maskAllowsPoint(usable_mask, point))
        {
            ++rank;
            continue;
        }
        if (hasNearbyPoint(occupied, point, min_distance))
        {
            ++rank;
            continue;
        }
        const int bucket = cellIndexForPoint(point, gray.size(),
                                             plane_cols, plane_rows);
        buckets[bucket].push_back({point, -static_cast<float>(rank)});
        ++rank;
    }

    for (auto &bucket : buckets)
    {
        std::sort(bucket.begin(), bucket.end(),
                  [](const LinePlaneCandidate &a,
                     const LinePlaneCandidate &b) {
                      return a.score > b.score;
                  });
    }

    std::vector<cv::Point2f> selected;
    selected.reserve(append_budget);
    bool progressed = true;
    for (size_t round = 0; static_cast<int>(selected.size()) < append_budget && progressed; ++round)
    {
        progressed = false;
        for (auto &bucket : buckets)
        {
            if (static_cast<int>(selected.size()) >= append_budget)
                break;
            if (round >= bucket.size())
                continue;
            const cv::Point2f &point = bucket[round].point;
            if (hasNearbyPoint(occupied, point, min_distance))
                continue;
            selected.push_back(point);
            occupied.push_back(point);
            progressed = true;
        }
    }

    if (selected.empty())
        return;

    const int overflow =
        std::max(0, static_cast<int>(n_pts.size() + selected.size()) - target_new_pts);
    if (overflow > 0)
        n_pts.resize(std::max(0, static_cast<int>(n_pts.size()) - overflow));
    n_pts.insert(n_pts.end(), selected.begin(), selected.end());

    ROS_INFO_THROTTLE(2.0,
                      "Line/plane structural corner points added=%zu/%d target=%d planes=%dx%d segments=%zu intersections=%d",
                      selected.size(), append_budget, target_pts, plane_cols, plane_rows,
                      structural_segments.size(), intersection_count);
}

void BaseFeatureTracker::setup_feature_frame(FeatureFrame & ff, vector<int> ids, vector<cv::Point2f> cur_pts, vector<cv::Point3f> cur_un_pts, vector<cv::Point3f> cur_pts_vel, int camera_id) {
    // ROS_INFO("Setup feature frame pts %ld un pts %ld vel %ld on Camera %d", cur_pts.size(), cur_un_pts.size(), cur_pts_vel.size(), camera_id);
    for (size_t i = 0; i < ids.size(); i++)
    {
        int feature_id = ids[i];
        double x, y ,z;
        x = cur_un_pts[i].x;
        y = cur_un_pts[i].y;
        z = cur_un_pts[i].z;
        double p_u, p_v;
        p_u = cur_pts[i].x;
        p_v = cur_pts[i].y;
        double velocity_x, velocity_y, velocity_z;
        velocity_x = cur_pts_vel[i].x;
        velocity_y = cur_pts_vel[i].y;
        velocity_z = cur_pts_vel[i].z;

        TrackFeatureNoId xyz_uv_velocity;
        xyz_uv_velocity << x, y, z, p_u, p_v, velocity_x, velocity_y, velocity_z;

        // ROS_INFO("FeaturePts Id %d; Cam %d; pos %f, %f, %f uv %f, %f, vel %f, %f, %f", feature_id, camera_id,
            // x, y, z, p_u, p_v, velocity_x, velocity_y, velocity_z);
        ff[feature_id].emplace_back(camera_id,  xyz_uv_velocity);
    }
 }



vector<cv::Point2f> opticalflow_track(vector<cv::Mat> * cur_pyr, 
                        vector<cv::Mat> * prev_pyr, vector<cv::Point2f> & prev_pts, 
                        vector<int> & ids, vector<int> & track_cnt, std::set<int> removed_pts, std::map<int, cv::Point2f> prediction_points) {
    if (prev_pts.size() == 0) {
        return vector<cv::Point2f>();
    }

    TicToc tic;
    vector<uchar> status;

    for (size_t i = 0; i < ids.size(); i ++) {
        int _id = ids[i];
        if (removed_pts.find(_id) == removed_pts.end()) {
            status.push_back(1);
        } else {
            status.push_back(0);
        }
    }

    reduceVector(prev_pts, status);
    reduceVector(ids, status);
    reduceVector(track_cnt, status);

    if (prev_pts.size() == 0) {
        return vector<cv::Point2f>();
    }

    vector<cv::Point2f> cur_pts = get_predict_pts(ids, prev_pts, prediction_points);
    TicToc t_og;
    status.clear();
    vector<float> err;
    cv::calcOpticalFlowPyrLK(*prev_pyr, *cur_pyr, prev_pts, cur_pts, status, err, WIN_SIZE, PYR_LEVEL);
    std::cout << "Prev pts" << prev_pts.size() << std::endl;    
    if(FLOW_BACK)
    {
        vector<cv::Point2f> reverse_pts;
        vector<uchar> reverse_status;
        cv::calcOpticalFlowPyrLK(*cur_pyr, *prev_pyr, cur_pts, reverse_pts, reverse_status, err, WIN_SIZE, PYR_LEVEL);

        for(size_t i = 0; i < status.size(); i++)
        {
            if(status[i] && reverse_status[i] && distance(prev_pts[i], reverse_pts[i]) <= 0.5)
            {
                status[i] = 1;
            }
            else
                status[i] = 0;
        }
    }
    // printf("gpu temporal optical flow costs: %f ms\n",t_og.toc());

    reduceVector(prev_pts, status);
    reduceVector(cur_pts, status);
    reduceVector(ids, status);
    reduceVector(track_cnt, status);

#ifdef PERF_OUTPUT
    ROS_INFO("Optical flow costs: %fms Pts %ld", t_og.toc(), ids.size());
#endif

    //printf("track cnt %d\n", (int)ids.size());

    for (auto &n : track_cnt)
        n++;

    return cur_pts;
}

vector<cv::Point2f> opticalflow_track(cv::Mat & cur_img, vector<cv::Mat> * cur_pyr, 
                        cv::Mat & prev_img, vector<cv::Mat> * prev_pyr, vector<cv::Point2f> & prev_pts, 
                        vector<int> & ids, vector<int> & track_cnt, std::set<int> removed_pts, std::map<int, cv::Point2f> prediction_points) {
    if (prev_pts.size() == 0) {
        return vector<cv::Point2f>();
    }
    TicToc tic;
    vector<uchar> status;

    for (size_t i = 0; i < ids.size(); i ++) {
        int _id = ids[i];
        if (removed_pts.find(_id) == removed_pts.end()) {
            status.push_back(1);
        } else {
            status.push_back(0);
        }
    }

    reduceVector(prev_pts, status);
    reduceVector(ids, status);
    reduceVector(track_cnt, status);
    
    if (prev_pts.size() == 0) {
        return vector<cv::Point2f>();
    }

    vector<cv::Point2f> cur_pts = get_predict_pts(ids, prev_pts, prediction_points);

    TicToc t_og;
    status.clear();
    vector<float> err;
    
    TicToc t_build;

    TicToc t_calc;
    cv::calcOpticalFlowPyrLK(*prev_pyr, *cur_pyr, prev_pts, cur_pts, status, err, WIN_SIZE, PYR_LEVEL, 
        cv::TermCriteria(cv::TermCriteria::COUNT+cv::TermCriteria::EPS, 30, 0.01), cv::OPTFLOW_USE_INITIAL_FLOW);
    // cv::calcOpticalFlowPyrLK(prev_img, cur_img, prev_pts, cur_pts, status, err, WIN_SIZE, PYR_LEVEL);
    // std::cout << "Track img Prev pts" << prev_pts.size() << " TS " << t_calc.toc() << std::endl;    
    if(FLOW_BACK)
    {
        vector<cv::Point2f> reverse_pts = prev_pts;
        vector<uchar> reverse_status;
        cv::calcOpticalFlowPyrLK(*cur_pyr, *prev_pyr, cur_pts, reverse_pts, reverse_status, err, WIN_SIZE, PYR_LEVEL,
            cv::TermCriteria(cv::TermCriteria::COUNT+cv::TermCriteria::EPS, 30, 0.01), cv::OPTFLOW_USE_INITIAL_FLOW);
        // cv::calcOpticalFlowPyrLK(cur_img, prev_img, cur_pts, reverse_pts, reverse_status, err, WIN_SIZE, PYR_LEVEL);

        for(size_t i = 0; i < status.size(); i++)
        {
            if(i < reverse_status.size() && status[i] && reverse_status[i] && distance(prev_pts[i], reverse_pts[i]) <= 0.5)
            {
                status[i] = 1;
            }
            else
                status[i] = 0;
        }
    }

    for (int i = 0; i < int(cur_pts.size()); i++){
        if (status[i] && !inBorder(cur_pts[i], cur_img.size())) {
            status[i] = 0;
        }
    }   
    reduceVector(prev_pts, status);
    reduceVector(cur_pts, status);
    reduceVector(ids, status);
    if(track_cnt.size() > 0) {
        reduceVector(track_cnt, status);
    }

    // std::cout << "Cur pts" << cur_pts.size() << std::endl;


#ifdef PERF_OUTPUT
    ROS_INFO("Optical flow costs: %fms Pts %ld", t_og.toc(), ids.size());
#endif

    //printf("track cnt %d\n", (int)ids.size());

    for (auto &n : track_cnt)
        n++;

    return cur_pts;
} 

map<int, cv::Point2f> pts_map(vector<int> ids, vector<cv::Point2f> cur_pts) {
    map<int, cv::Point2f> prevMap;
    for (unsigned int i = 0; i < ids.size(); i ++) {
        prevMap[ids[i]] = cur_pts[i];
    }
    return prevMap;
}

void BaseFeatureTracker::drawTrackImage(cv::Mat & img, vector<cv::Point2f> pts, vector<int> ids, map<int, cv::Point2f> prev_pts, map<int, cv::Point2f> predictions) {
    char idtext[10] = {0};
    for (size_t j = 0; j < pts.size(); j++) {
        //Not tri
        //Not solving
        //Just New point yellow
        cv::Scalar color = cv::Scalar(0, 255, 255);
        if (pts_status.find(ids[j]) != pts_status.end()) {
            int status = pts_status[ids[j]];
            if (status < 0) {
                //Removed points
                color = cv::Scalar(0, 0, 0);
            }

            if (status == 1) {
                //Good pt; But not used for solving; Blue 
                color = cv::Scalar(255, 0, 0);
            }

            if (status == 2) {
                //Bad pt; Red
                color = cv::Scalar(0, 0, 255);
            }

            if (status == 3) {
                //Good pt for solving; Green
                color = cv::Scalar(0, 255, 0);
            }

        }

        cv::circle(img, pts[j], 1, color, 2);
        sprintf(idtext, "%d", ids[j]);
	    cv::putText(img, idtext, pts[j] - cv::Point2f(5, 0), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
    }

    // for (auto it : predictions) {
    //     auto _id = it.first;
    //     auto pt = it.second;
    //     cv::Scalar color(255, 255, 0);
    //     cv::circle(img, pt, 1, color, 2);

    //     sprintf(idtext, "P%d", _id);
	//     cv::putText(img, idtext, pt + cv::Point2f(5, 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1);
    // }

    for (size_t i = 0; i < ids.size(); i++)
    {
        int id = ids[i];
        auto mapIt = prev_pts.find(id);
        if(mapIt != prev_pts.end()) {
            cv::arrowedLine(img, mapIt->second, pts[i], cv::Scalar(0, 255, 0), 1, 8, 0, 0.2);
        }
    }
}

#ifdef USE_CUDA
vector<cv::Point2f> opticalflow_track(cv::cuda::GpuMat & cur_img, 
                        std::vector<cv::cuda::GpuMat> & prev_pyr, vector<cv::Point2f> & prev_pts, 
                        vector<int> & ids, vector<int> & track_cnt, std::set<int> removed_pts,
                        bool is_lr_track, std::map<int, cv::Point2f> prediction_points) {


    TicToc tic1;
    auto cur_pyr = buildImagePyramid(cur_img);
    
    if (prev_pts.size() == 0) {
        if (!is_lr_track)
            prev_pyr = cur_pyr;
        return vector<cv::Point2f>();
    }

    TicToc tic;
    vector<uchar> status;

    for (size_t i = 0; i < ids.size(); i ++) {
        int _id = ids[i];
        if (removed_pts.find(_id) == removed_pts.end()) {
            status.push_back(1);
        } else {
            status.push_back(0);
        }
    }

    reduceVector(prev_pts, status);
    reduceVector(ids, status);
    if(track_cnt.size() > 0) {
        reduceVector(track_cnt, status);
    }

    if (prev_pts.size() == 0) {
        if (!is_lr_track)
            prev_pyr = cur_pyr;
        return vector<cv::Point2f>();
    }

    vector<cv::Point2f> cur_pts = get_predict_pts(ids, prev_pts, prediction_points);

    TicToc t_og;
    cv::cuda::GpuMat prev_gpu_pts(prev_pts);
    cv::cuda::GpuMat cur_gpu_pts(cur_pts);
    cv::cuda::GpuMat gpu_status;
    cv::cuda::GpuMat gpu_err;
    vector<float> err;
    status.clear();

    //Assume No Prediction Need to add later
    cv::Ptr<cv::cuda::SparsePyrLKOpticalFlow> d_pyrLK_sparse = cv::cuda::SparsePyrLKOpticalFlow::create(
        cv::Size(21, 21), 3, 30, true);

    d_pyrLK_sparse->calc(prev_pyr, cur_pyr, prev_gpu_pts, cur_gpu_pts, gpu_status, gpu_err);
    
    cur_gpu_pts.download(cur_pts);
    gpu_err.download(err);

    gpu_status.download(status);

    if(FLOW_BACK)
    {
        // ROS_INFO("Is flow back");
        cv::cuda::GpuMat reverse_gpu_status;
        cv::cuda::GpuMat reverse_gpu_pts = prev_gpu_pts;
        cv::Ptr<cv::cuda::SparsePyrLKOpticalFlow> d_pyrLK_sparse = cv::cuda::SparsePyrLKOpticalFlow::create(
            cv::Size(21, 21), 3, 30, true);
        d_pyrLK_sparse->calc(cur_pyr, prev_pyr, cur_gpu_pts, reverse_gpu_pts, reverse_gpu_status);

        vector<cv::Point2f> reverse_pts(reverse_gpu_pts.cols);
        reverse_gpu_pts.download(reverse_pts);

        vector<uchar> reverse_status(reverse_gpu_status.cols);
        reverse_gpu_status.download(reverse_status);

        for(size_t i = 0; i < status.size(); i++)
        {
            if(status[i] && reverse_status[i] && distance(prev_pts[i], reverse_pts[i]) <= 0.5)
            {
                status[i] = 1;
            }
            else
                status[i] = 0;
        }
    }
    // printf("gpu temporal optical flow costs: %f ms\n",t_og.toc());
    for (int i = 0; i < int(cur_pts.size()); i++){
        if (status[i] && !inBorder(cur_pts[i], cur_img.size())) {
            status[i] = 0;
        }
    }   
    reduceVector(prev_pts, status);
    reduceVector(cur_pts, status);
    reduceVector(ids, status);
    if(track_cnt.size() > 0) {
        reduceVector(track_cnt, status);
    }

    if (ENABLE_PERF_OUTPUT) {
        ROS_INFO("Optical flow costs: %fms Pts %ld", t_og.toc(), ids.size());
    }

    //printf("track cnt %d\n", (int)ids.size());
    if (!is_lr_track)
        prev_pyr = cur_pyr;

    for (auto &n : track_cnt)
        n++;

    return cur_pts;
}

std::vector<cv::cuda::GpuMat> buildImagePyramid(const cv::cuda::GpuMat& prevImg, int maxLevel_) {
    std::vector<cv::cuda::GpuMat> prevPyr;
    prevPyr.resize(maxLevel_ + 1);

    int cn = prevImg.channels();

    CV_Assert(cn == 1 || cn == 3 || cn == 4);

    prevPyr[0] = prevImg;
    for (int level = 1; level <= maxLevel_; ++level) {
        cv::cuda::pyrDown(prevPyr[level - 1], prevPyr[level]);
    }

    return prevPyr;
}

void detectPoints(const cv::cuda::GpuMat & img, vector<cv::Point2f> & n_pts, 
        vector<cv::Point2f> & cur_pts, int require_pts) {
    int lack_up_top_pts = require_pts - static_cast<int>(cur_pts.size());

    TicToc tic;
    

    if (lack_up_top_pts > require_pts/4) {

        // ROS_INFO("Lack %d pts; Require %d will detect %d", lack_up_top_pts, require_pts, lack_up_top_pts > require_pts/4);
        cv::Ptr<cv::cuda::CornersDetector> detector = cv::cuda::createGoodFeaturesToTrackDetector(
            img.type(), lack_up_top_pts, 0.01, MIN_DIST);
        cv::cuda::GpuMat d_prevPts;
        detector->detect(img, d_prevPts);


        std::vector<cv::Point2f> n_pts_tmp;

        // std::cout << "d_prevPts size: "<< d_prevPts.size()<<std::endl;
        if(!d_prevPts.empty()) {
            n_pts_tmp = cv::Mat_<cv::Point2f>(cv::Mat(d_prevPts));
        }
        else {
            n_pts_tmp.clear();
        }

        n_pts.clear();

        if (cur_pts.size() > 0) {
            cv::flann::KDTreeIndexParams indexParams;
            // std::cout << cv::Mat(cur_pts).reshape(1) << std::endl;
            cv::flann::Index kdtree(cv::Mat(cur_pts).reshape(1), indexParams);

            for (auto & pt : n_pts_tmp) {
                std::vector<float> query;
                query.push_back(pt.x); //Insert the 2D point we need to find neighbours to the query
                query.push_back(pt.y); //Insert the 2D point we need to find neighbours to the query

                vector<int> indices;
                vector<float> dists;
                auto ret = kdtree.radiusSearch(query, indices, dists, MIN_DIST, 1);

                if (ret && indices.size() > 0) {
                    // printf("Ret %ld Found pt %d dis %f ", ret, indices[0], dists[0]);
                    // printf("New PT %f %f foundpt %f %f Skipping...\n", pt.x, pt.y, cur_pts[indices[0]].x, cur_pts[indices[0]].y);
                } else {
                    // printf("No nearest neighbors found\n");
                    n_pts.push_back(pt);
                }
            }
        } else {
            n_pts = n_pts_tmp;
            }
        }
    else {
        n_pts.clear();
    }
#ifdef PERF_OUTPUT
    ROS_INFO("Detected %ld npts %fms", n_pts.size(), tic.toc());
#endif

}

#endif


};
