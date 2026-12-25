#include "ros/ros.h"
#include "airsim_ros_wrapper.h"
#include <ros/spinner.h>
#include <csignal>
#include <atomic>

std::atomic<bool> g_terminate{false};

void signalHandler(int signal)
{
    ROS_INFO("Received signal %d, shutting down...", signal);
    g_terminate = true;
    ros::shutdown();
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "airsim_node", ros::init_options::NoSigintHandler);
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");

    // 注册信号处理器
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);

    std::string host_ip = "localhost";
    nh_private.getParam("host_ip", host_ip);
    
    std::unique_ptr<AirsimROSWrapper> airsim_ros_wrapper;
    try {
        airsim_ros_wrapper = std::make_unique<AirsimROSWrapper>(nh, nh_private, host_ip);
    } catch (const std::exception& e) {
        ROS_ERROR("Failed to initialize AirsimROSWrapper: %s", e.what());
        return 1;
    }

    if (airsim_ros_wrapper->is_used_img_timer_cb_queue_) {
        airsim_ros_wrapper->img_async_spinner_.start();
    }

    if (airsim_ros_wrapper->is_used_lidar_timer_cb_queue_) {
        airsim_ros_wrapper->lidar_async_spinner_.start();
    }

    // 使用自定义循环而不是 ros::spin()
    ros::Rate rate(30); // 30Hz
    while (ros::ok() && !g_terminate) {
        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("Shutting down AirSim ROS wrapper...");

    // 按正确顺序停止异步spinner
    if (airsim_ros_wrapper->is_used_img_timer_cb_queue_) {
        airsim_ros_wrapper->img_async_spinner_.stop();
    }

    if (airsim_ros_wrapper->is_used_lidar_timer_cb_queue_) {
        airsim_ros_wrapper->lidar_async_spinner_.stop();
    }

    // 显式销毁 AirSim 客户端
    ROS_INFO("Cleaning up AirSim connections...");
    airsim_ros_wrapper.reset();

    ROS_INFO("AirSim ROS wrapper shutdown complete.");
    return 0;
}



// #include "ros/ros.h"
// #include "airsim_ros_wrapper.h"
// #include <ros/spinner.h>

// int main(int argc, char** argv)
// {
//     ros::init(argc, argv, "airsim_node");
//     ros::NodeHandle nh;
//     ros::NodeHandle nh_private("~");

//     std::string host_ip = "localhost";
//     nh_private.getParam("host_ip", host_ip);
//     AirsimROSWrapper airsim_ros_wrapper(nh, nh_private, host_ip);

//     if (airsim_ros_wrapper.is_used_img_timer_cb_queue_) {
//         airsim_ros_wrapper.img_async_spinner_.start();
//     }

//     if (airsim_ros_wrapper.is_used_lidar_timer_cb_queue_) {
//         airsim_ros_wrapper.lidar_async_spinner_.start();
//     }

//     ros::spin();

//     return 0;
// }