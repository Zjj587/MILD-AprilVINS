#include "tag_map.h"

#include <cstdio>
#include <fstream>
#include <opencv2/core/eigen.hpp>
#include <opencv2/core.hpp>
#include <ros/console.h>

namespace
{
bool readVector3(const cv::FileNode &node, Eigen::Vector3d &value)
{
    if (node.empty() || !node.isSeq() || node.size() != 3)
        return false;
    value << static_cast<double>(node[0]), static_cast<double>(node[1]), static_cast<double>(node[2]);
    return value.allFinite();
}

bool readPose(const cv::FileNode &node, Eigen::Vector3d &position, Eigen::Quaterniond &orientation)
{
    if (node.empty())
        return false;

    if (node.isSeq() && node.size() == 7)
    {
        position << static_cast<double>(node[0]), static_cast<double>(node[1]), static_cast<double>(node[2]);
        orientation = Eigen::Quaterniond(static_cast<double>(node[6]), static_cast<double>(node[3]),
                                         static_cast<double>(node[4]), static_cast<double>(node[5]));
    }
    else
    {
        cv::Mat cv_pose;
        node >> cv_pose;
        if (cv_pose.rows != 4 || cv_pose.cols != 4)
            return false;
        Eigen::Matrix4d pose;
        cv::cv2eigen(cv_pose, pose);
        position = pose.block<3, 1>(0, 3);
        orientation = Eigen::Quaterniond(pose.block<3, 3>(0, 0));
    }

    if (!position.allFinite() || !orientation.coeffs().allFinite() || orientation.norm() < 1e-9)
        return false;
    orientation.normalize();
    return true;
}
} // namespace

void TagState::stateToParameters()
{
    orientation.normalize();
    parameters[0] = position.x();
    parameters[1] = position.y();
    parameters[2] = position.z();
    parameters[3] = orientation.x();
    parameters[4] = orientation.y();
    parameters[5] = orientation.z();
    parameters[6] = orientation.w();
}

void TagState::parametersToState()
{
    position = Eigen::Vector3d(parameters[0], parameters[1], parameters[2]);
    orientation = Eigen::Quaterniond(parameters[6], parameters[3], parameters[4], parameters[5]).normalized();
}

bool TagMap::load(const std::string &path, bool default_fixed)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened())
    {
        ROS_ERROR("Cannot open tag map: %s", path.c_str());
        return false;
    }

    const cv::FileNode tags = fs["tags"];
    if (tags.empty() || !tags.isSeq())
    {
        ROS_ERROR("Tag map %s must contain a 'tags' sequence", path.c_str());
        return false;
    }

    std::map<int, TagState> loaded;
    for (auto it = tags.begin(); it != tags.end(); ++it)
    {
        TagState state;
        state.id = static_cast<int>((*it)["id"]);
        state.size = static_cast<double>((*it)["size"]);
        state.fixed = (*it)["fixed"].empty() ? default_fixed : static_cast<int>((*it)["fixed"]) != 0;

        cv::FileNode pose_node = (*it)["pose"];
        if (pose_node.empty())
            pose_node = (*it)["T_world_tag"];
        if (state.id < 0 || state.size <= 0.0 ||
            !readPose(pose_node, state.prior_position, state.prior_orientation))
        {
            ROS_ERROR("Invalid tag entry in %s (id=%d, size=%g)", path.c_str(), state.id, state.size);
            return false;
        }

        readVector3((*it)["position_sigma"], state.position_sigma);
        if (!readVector3((*it)["rotation_sigma"], state.rotation_sigma))
        {
            Eigen::Vector3d rotation_sigma_deg;
            if (readVector3((*it)["rotation_sigma_deg"], rotation_sigma_deg))
                state.rotation_sigma = rotation_sigma_deg * M_PI / 180.0;
        }

        if ((state.position_sigma.array() <= 0.0).any() || (state.rotation_sigma.array() <= 0.0).any())
        {
            ROS_ERROR("Tag %d has non-positive prior sigma", state.id);
            return false;
        }
        if (loaded.count(state.id))
        {
            ROS_ERROR("Duplicate tag id %d in %s", state.id, path.c_str());
            return false;
        }

        state.position = state.prior_position;
        state.orientation = state.prior_orientation;
        state.stateToParameters();
        loaded.emplace(state.id, state);
    }

    tags_.swap(loaded);
    ROS_INFO("Loaded %zu tags from %s", tags_.size(), path.c_str());
    return !tags_.empty();
}

bool TagMap::save(const std::string &path) const
{
    if (path.empty())
        return false;

    const std::string temporary = path + ".tmp";
    cv::FileStorage fs(temporary, cv::FileStorage::WRITE);
    if (!fs.isOpened())
    {
        ROS_ERROR("Cannot write refined tag map: %s", temporary.c_str());
        return false;
    }

    fs << "format_version" << 1;
    fs << "tags" << "[";
    for (const auto &entry : tags_)
    {
        const TagState &tag = entry.second;
        fs << "{";
        fs << "id" << tag.id;
        fs << "size" << tag.size;
        fs << "fixed" << static_cast<int>(tag.fixed);
        fs << "pose" << "[" << tag.position.x() << tag.position.y() << tag.position.z()
           << tag.orientation.x() << tag.orientation.y() << tag.orientation.z() << tag.orientation.w() << "]";
        fs << "position_sigma" << "[" << tag.position_sigma.x() << tag.position_sigma.y() << tag.position_sigma.z() << "]";
        fs << "rotation_sigma" << "[" << tag.rotation_sigma.x() << tag.rotation_sigma.y() << tag.rotation_sigma.z() << "]";
        fs << "observation_count" << static_cast<int>(tag.observation_count);
        fs << "}";
    }
    fs << "]";
    fs.release();

    if (std::rename(temporary.c_str(), path.c_str()) != 0)
    {
        ROS_ERROR("Cannot atomically replace tag map output %s", path.c_str());
        std::remove(temporary.c_str());
        return false;
    }
    return true;
}

void TagMap::reset()
{
    for (auto &entry : tags_)
    {
        TagState &tag = entry.second;
        tag.position = tag.prior_position;
        tag.orientation = tag.prior_orientation;
        tag.observation_count = 0;
        tag.last_seen = -1.0;
        tag.initialized_from_observation = false;
        tag.stateToParameters();
    }
}

TagState *TagMap::find(int id)
{
    auto it = tags_.find(id);
    return it == tags_.end() ? nullptr : &it->second;
}

const TagState *TagMap::find(int id) const
{
    auto it = tags_.find(id);
    return it == tags_.end() ? nullptr : &it->second;
}
