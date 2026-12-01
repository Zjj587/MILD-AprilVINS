#include "fisheyeNode.hpp"

#include <algorithm>
#include <cstdlib>
#include <string>

#ifdef USE_BACKWARD
#define BACKWARD_HAS_DW 1
#include <backward.hpp>
namespace backward
{
    backward::SignalHandling sh;
}
#endif


class VinsNodeFisheye :  public VinsNodeBaseClass
{
    public:
        VinsNodeFisheye(ros::NodeHandle & nh)
        {
            Init(nh);
        }
};

int main(int argc, char **argv)
{
    cv::setNumThreads(1);
    ros::init(argc, argv, "vins_estimator");
    ros::NodeHandle n("~");
    ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Info);


    VinsNodeFisheye fisheye(n);

    int spinner_threads = 3;
    if (const char *env_threads = std::getenv("VINS_SPINNER_THREADS"))
    {
        try
        {
            spinner_threads = std::stoi(env_threads);
        }
        catch (...)
        {
            spinner_threads = 3;
        }
    }
    spinner_threads = std::max(1, spinner_threads);
    ROS_INFO("Using VINS spinner threads: %d", spinner_threads);
    ros::MultiThreadedSpinner spinner(spinner_threads);
    spinner.spin();
    return 0;
}
