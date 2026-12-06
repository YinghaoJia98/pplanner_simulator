//
// Created by zixin on 11/1/21.
//
// stl
#include <memory>
#include <thread>
#include <chrono>
#include <atomic>

// ROS
#include <ros/ros.h>
#include <ros/console.h>

// control parameters
#include "A1Params.h"
// A1 control
#include "GazeboA1ROS.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "gazebo_a1_qp_ctrl");
    ros::NodeHandle nh;

    // change ros logger
    if (ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Debug))
    {
        ros::console::notifyLoggerLevelsChanged();
    }

    const bool use_mpc = nh.param("stance_leg_control_type", 1) == 1;
    const double grf_period_ms = use_mpc ? 2.5 : GRF_UPDATE_FREQUENCY;
    const auto sleep_for = [use_mpc](double period_ms)
    {
        if (use_mpc)
        {
            std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(period_ms));
        }
        else
        {
            ros::Duration(period_ms / 1000.0).sleep();
        }
    };

    // create a1 controller
    std::unique_ptr<GazeboA1ROS> a1 = std::make_unique<GazeboA1ROS>(nh);

    ros::AsyncSpinner spinner(12);
    spinner.start();
    a1->autoStartFixedStandWithPoseReset();

    std::atomic<bool> control_execute{true};

    // Compute ground reaction forces on the GRF loop.
    std::thread compute_foot_forces_grf_thread([&]()
                                               {
        ros::Time prev = ros::Time::now();
        while (control_execute.load() && ros::ok())
        {
            sleep_for(grf_period_ms);
            if (!ros::ok())
                break;

            const ros::Time now = ros::Time::now();
            const double dt = (now - prev).toSec();
            const bool had_clock = !prev.isZero();
            prev = now;
            if (!had_clock || dt < 0.0)
                continue;

            if (!a1->update_foot_forces_grf(dt))
            {
                ROS_ERROR("Gazebo A1 GRF loop terminated.");
                control_execute.store(false);
                ros::shutdown();
                break;
            }
        } });

    // Advance the gait and publish joint commands on the main loop.
    std::thread main_thread([&]()
                            {
        ros::Time start = ros::Time::now();
        ros::Time prev = start;
        while (control_execute.load() && ros::ok())
        {
            sleep_for(MAIN_UPDATE_FREQUENCY);
            if (!ros::ok())
                break;

            const ros::Time now = ros::Time::now();
            const double dt = (now - prev).toSec();
            const bool had_clock = !prev.isZero();
            prev = now;
            if (!had_clock || dt < 0.0)
            {
                start = now;
                continue;
            }

            // Swing velocities use finite differences in simulation time.
            if (dt == 0.0)
                continue;

            if (!a1->main_update((now - start).toSec(), dt) || !a1->send_cmd())
            {
                ROS_ERROR("Gazebo A1 main control loop terminated.");
                control_execute.store(false);
                ros::shutdown();
                break;
            }
        } });

    compute_foot_forces_grf_thread.join();
    main_thread.join();

    return 0;
}
