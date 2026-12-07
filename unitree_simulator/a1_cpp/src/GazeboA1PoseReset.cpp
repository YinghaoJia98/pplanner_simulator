#include "GazeboA1ROS.h"

#include <algorithm>
#include <cmath>
#include <condition_variable>

#include <controller_manager_msgs/ListControllers.h>
#include <gazebo_msgs/GetJointProperties.h>
#include <gazebo_msgs/GetModelState.h>
#include <gazebo_msgs/GetPhysicsProperties.h>
#include <gazebo_msgs/SetModelConfiguration.h>
#include <gazebo_msgs/SetModelState.h>
#include <ros/connection.h>
#include <ros/service_manager.h>
#include <ros/service_server_link.h>
#include <std_srvs/Empty.h>

namespace
{
    const char *const model_name = "a1_gazebo";
    const double pose_tolerance = 1e-4;

    template <class Service>
    bool callGazebo(const std::string &name, Service &service,
                    const ros::SteadyTime &deadline, std::string &message)
    {
        const auto md5 = ros::service_traits::md5sum<Service>();
        const auto remaining = [&deadline]()
        { return (deadline - ros::SteadyTime::now()).toSec(); };
        if (remaining() > 0.0)
        {
            auto link = ros::ServiceManager::instance()->createServiceServerLink(name, false, md5, md5, {});
            if (link)
            {
                const auto request = ros::serialization::serializeMessage(service.request);
                ros::SerializedMessage response;
                std::mutex mutex;
                std::condition_variable condition;
                bool finished = false;
                // ServiceClient::call has no timeout. Dropping this request's connection releases the waiting caller.
                std::thread watchdog([&]()
                                     {
                std::unique_lock<std::mutex> lock(mutex);
                if (!condition.wait_for(lock, std::chrono::duration<double>(remaining()), [&] { return finished; }))
                {
                    lock.unlock();
                    link->getConnection()->drop(ros::Connection::TransportDisconnect);
                } });
                const bool received = link->call(request, response);
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    finished = true;
                }
                condition.notify_one();
                watchdog.join();
                if (received)
                {
                    try
                    {
                        ros::serialization::deserializeMessage(response, service.response);
                        return true;
                    }
                    catch (const std::exception &error)
                    {
                        message = "Could not read response from " + name + ": " + error.what();
                        return false;
                    }
                }
            }
        }

        message = "Could not complete " + name + " within the pose reset";
        return false;
    }

    template <class Service>
    bool callGazeboChecked(const std::string &name, Service &service,
                           const ros::SteadyTime &deadline, std::string &message)
    {
        if (!callGazebo(name, service, deadline, message))
            return false;
        if (service.response.success)
            return true;

        message = name + ": " + service.response.status_message;
        return false;
    }
} // namespace

bool GazeboA1ROS::resetStandPoseCallback(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response)
{
    std::lock_guard<std::mutex> lock(fixed_stand_mutex);
    if (last_motor_command == MotorCommandMode::Gait || (hasInitializedTheController && !isFixedStandMode))
    {
        response.success = false;
        response.message = "Enter fixed stand and let it publish before resetting the pose";
        return true;
    }

    const bool prepare_fixed_stand = hasInitializedTheController || last_motor_command == MotorCommandMode::FixedStand;
    response.success = resetModelPose(prepare_fixed_stand, response.message);
    return true;
}

bool GazeboA1ROS::resetModelPose(bool prepare_fixed_stand, std::string &message)
{
    if (reset_spawn_xy_state == ResetSpawnXYState::Invalid)
    {
        message = "Expected finite reset_stand_spawn_x and reset_stand_spawn_y values";
        return false;
    }

    ros::NodeHandle private_nh("~");
    std::vector<double> base_pose{0.0, 0.0, 0.338, 0.0, 0.0, 0.0};
    std::vector<double> joint_pose(std::begin(targetJointPoseForFixedStandMode),
                                   std::end(targetJointPoseForFixedStandMode));
    double timeout = 5.0;
    const auto read_pose = [&private_nh](const std::string &param, std::vector<double> &values)
    {
        const auto size = values.size();
        if (private_nh.hasParam(param) && !private_nh.getParam(param, values))
            return false;
        return values.size() == size &&
               std::all_of(values.begin(), values.end(), [](double value)
                           { return std::isfinite(value); });
    };
    if (!read_pose("reset_stand_base_pose", base_pose) || !read_pose("reset_stand_joint_positions", joint_pose))
    {
        message = "Expected six finite base pose values (x, y, z, roll, pitch, yaw) and twelve finite joint angles";
        return false;
    }
    if (reset_spawn_xy_state == ResetSpawnXYState::Valid)
    {
        std::copy(reset_spawn_xy.begin(), reset_spawn_xy.end(), base_pose.begin());
    }
    if ((private_nh.hasParam("reset_stand_timeout") && !private_nh.getParam("reset_stand_timeout", timeout)) ||
        !std::isfinite(timeout) || timeout <= 0.0)
    {
        message = "reset_stand_timeout must be a positive wall-clock duration";
        return false;
    }

    gazebo_msgs::SetModelConfiguration set_joints;
    set_joints.request.model_name = model_name;
    set_joints.request.joint_positions = joint_pose;
    std::vector<std::string> controllers;
    for (const char *leg : {"FL", "FR", "RL", "RR"})
    {
        for (const char *joint : {"hip", "thigh", "calf"})
        {
            const auto prefix = std::string(leg) + "_" + joint;
            set_joints.request.joint_names.push_back(prefix + "_joint");
            controllers.push_back(prefix + "_controller");
        }
    }

    const auto started = ros::SteadyTime::now();
    const auto deadline = started + ros::WallDuration(timeout);
    const std::vector<std::string> service_names{
        "/gazebo/get_model_state", "/gazebo/get_physics_properties",
        "/gazebo/pause_physics", "/gazebo/unpause_physics",
        "/gazebo/set_model_state", "/gazebo/set_model_configuration", "/gazebo/get_joint_properties"};

    gazebo_msgs::GetModelState get_model;
    get_model.request.model_name = model_name;
    get_model.request.relative_entity_name = "world";
    const auto ready = [&]()
    {
        for (const auto &name : service_names)
        {
            if (!ros::service::exists(name, false))
            {
                message = "Waiting for " + name;
                return false;
            }
        }
        if (!callGazeboChecked("/gazebo/get_model_state", get_model, deadline, message))
            return false;
        if (!prepare_fixed_stand)
            return true;

        const std::string list_name = "/a1_gazebo/controller_manager/list_controllers";
        controller_manager_msgs::ListControllers list;
        if (!ros::service::exists(list_name, false))
        {
            message = "Waiting for " + list_name;
            return false;
        }
        if (!callGazebo(list_name, list, deadline, message))
            return false;

        for (std::size_t i = 0; i < controllers.size(); ++i)
        {
            const auto running = std::find_if(list.response.controller.begin(), list.response.controller.end(),
                                              [&](const auto &controller)
                                              { return controller.name == controllers[i] && controller.state == "running"; });
            if (running == list.response.controller.end() || pub_joint_cmd[i].getNumSubscribers() == 0)
            {
                message = "Waiting for " + controllers[i] + " to run and subscribe to its command topic";
                return false;
            }
        }
        return true;
    };
    while (!ready())
    {
        if (!ros::ok() || ros::SteadyTime::now() >= deadline)
            return false;
        ros::WallDuration(0.05).sleep();
    }

    gazebo_msgs::GetPhysicsProperties physics;
    if (!callGazeboChecked("/gazebo/get_physics_properties", physics, deadline, message))
        return false;
    const bool was_paused = physics.response.pause;
    std_srvs::Empty pause;
    if (!was_paused && !callGazebo("/gazebo/pause_physics", pause, deadline, message))
        return false;

    // A failed reset may have changed part of the pose. Keep physics paused until the caller retries or inspects it.
    const auto failed = [&message]()
    {
        message += "; physics left paused";
        return false;
    };

    gazebo_msgs::SetModelState set_model;
    auto &state = set_model.request.model_state;
    state.model_name = model_name;
    state.reference_frame = "world";
    state.pose.position.x = base_pose[0];
    state.pose.position.y = base_pose[1];
    state.pose.position.z = base_pose[2];
    const Eigen::Quaterniond rotation =
        Eigen::AngleAxisd(base_pose[5], Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(base_pose[4], Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(base_pose[3], Eigen::Vector3d::UnitX());
    state.pose.orientation.w = rotation.w();
    state.pose.orientation.x = rotation.x();
    state.pose.orientation.y = rotation.y();
    state.pose.orientation.z = rotation.z();
    // The default ModelState twist is zero.
    if (!callGazeboChecked("/gazebo/set_model_state", set_model, deadline, message) ||
        !callGazeboChecked("/gazebo/set_model_configuration", set_joints, deadline, message) ||
        !callGazeboChecked("/gazebo/get_model_state", get_model, deadline, message))
        return failed();

    const auto &observed = get_model.response.pose;
    const Eigen::Vector3d position_error(observed.position.x - state.pose.position.x,
                                         observed.position.y - state.pose.position.y,
                                         observed.position.z - state.pose.position.z);
    const auto &q = observed.orientation;
    const Eigen::Quaterniond observed_rotation(q.w, q.x, q.y, q.z);
    if (!(position_error.norm() <= pose_tolerance &&
          std::abs(observed_rotation.norm() - 1.0) <= pose_tolerance &&
          observed_rotation.angularDistance(rotation) <= pose_tolerance))
    {
        message = "Gazebo base pose readback did not match the requested pose";
        return failed();
    }

    for (std::size_t i = 0; i < joint_pose.size(); ++i)
    {
        gazebo_msgs::GetJointProperties joint;
        joint.request.joint_name = std::string(model_name) + "::" + set_joints.request.joint_names[i];
        if (!callGazeboChecked("/gazebo/get_joint_properties", joint, deadline, message))
            return failed();
        if (joint.response.position.empty() ||
            !(std::abs(joint.response.position.front() - joint_pose[i]) <= pose_tolerance))
        {
            message = "Gazebo joint readback did not match the requested position for " + joint.request.joint_name;
            return failed();
        }
    }

    if (prepare_fixed_stand)
    {
        resetTheCommandForFixedStandMode(&joint_pose);
        publishFixedStandMode(false);
    }

    if (!was_paused && !callGazebo("/gazebo/unpause_physics", pause, deadline, message))
    {
        message += "; Gazebo pause state unconfirmed";
        return false;
    }

    message = "Gazebo base and all 12 joint positions reset and verified";
    ROS_INFO_STREAM(message << " in " << (ros::SteadyTime::now() - started).toSec() << " wall seconds");
    return true;
}
