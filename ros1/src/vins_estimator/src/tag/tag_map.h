#pragma once

#include <array>
#include <cmath>
#include <map>
#include <mutex>
#include <string>
#include <Eigen/Dense>

struct TagState
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    int id = -1;
    double size = 0.0;
    bool fixed = false;

    Eigen::Vector3d prior_position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond prior_orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d position_sigma = Eigen::Vector3d::Constant(0.10);
    Eigen::Vector3d rotation_sigma = Eigen::Vector3d::Constant(10.0 * M_PI / 180.0);

    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    std::array<double, 7> parameters{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0}};

    size_t observation_count = 0;
    double last_seen = -1.0;
    bool initialized_from_observation = false;

    void stateToParameters();
    void parametersToState();
};

class TagMap
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    bool load(const std::string &path, bool default_fixed);
    bool save(const std::string &path) const;
    void reset();

    TagState *find(int id);
    const TagState *find(int id) const;
    std::map<int, TagState> &tags() { return tags_; }
    const std::map<int, TagState> &tags() const { return tags_; }
    bool empty() const { return tags_.empty(); }

  private:
    std::map<int, TagState> tags_;
};
