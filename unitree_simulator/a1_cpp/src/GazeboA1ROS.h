//
// Created by zixin on 11/1/21.
//

#ifndef A1_CPP_GAZEBOA1ROS_H
#define A1_CPP_GAZEBOA1ROS_H

#include <array>
#include <atomic>
#include <mutex>
#include <string>
#include <vector>

// std
#include <Eigen/Dense>
#include <memory>
#include <set>
#include <chrono>
#include <map>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <fstream>

// ROS
#include <ros/ros.h>
#include <sensor_msgs/Joy.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/JointState.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <geometry_msgs/WrenchStamped.h>
#include <geometry_msgs/PointStamped.h>
#include <unitree_legged_msgs/MotorState.h>
#include <unitree_legged_msgs/MotorCmd.h>
#include <unitree_legged_msgs/LowCmd.h>
// #include <gazebo_msgs/ModelStates.h>

// control parameters
#include "A1Params.h"
#include "A1CtrlStates.h"
#include "A1RobotControl.h"
#include "A1BasicEKF.h"
#include "legKinematics/A1Kinematics.h"
#include "utils/Utils.h"

#include "utils/filter.hpp"

#include <std_srvs/Trigger.h>

class GazeboA1ROS
{
public:
    GazeboA1ROS(ros::NodeHandle &_nh);

    bool update_foot_forces_grf(double dt);

    bool main_update(double t, double dt);

    bool send_cmd();
    void autoStartFixedStandWithPoseReset();

    // callback functions
    void gt_pose_callback(const nav_msgs::Odometry::ConstPtr &odom);

    void imu_callback(const sensor_msgs::Imu::ConstPtr &imu);

    void joy_callback(const sensor_msgs::Joy::ConstPtr &joy_msg);

    void FL_hip_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void FL_thigh_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void FL_calf_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void FR_hip_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void FR_thigh_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void FR_calf_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void RL_hip_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void RL_thigh_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void RL_calf_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void RR_hip_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void RR_thigh_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void RR_calf_state_callback(const unitree_legged_msgs::MotorState &a1_joint_state);

    void FL_foot_contact_callback(const geometry_msgs::WrenchStamped &force);

    void FR_foot_contact_callback(const geometry_msgs::WrenchStamped &force);

    void RL_foot_contact_callback(const geometry_msgs::WrenchStamped &force);

    void RR_foot_contact_callback(const geometry_msgs::WrenchStamped &force);

    void resetTheCommandForFixedStandMode(const std::vector<double> *reset_joint_pose = nullptr);
    void publishFixedStandMode(bool advance_ramp = true);

    void RegisterServers();

private:
    ros::NodeHandle nh;

    // 0,  1,  2: FL_hip, FL_thigh, FL_calf
    // 3,  4,  5: FR_hip, FR_thigh, FR_calf
    // 6,  7,  8: RL_hip, RL_thigh, RL_calf
    // 9, 10, 11: RR_hip, RR_thigh, RR_calf
    ros::Publisher pub_joint_cmd[12];
    ros::Subscriber sub_joint_msg[12];
    ros::Publisher pub_euler_d;

    // 0, 1, 2, 3: FL, FR, RL, RR
    ros::Subscriber sub_foot_contact_msg[4];
    ros::Subscriber sub_gt_pose_msg;
    ros::Subscriber sub_imu_msg;
    // ros::Subscriber sub_joy_msg;

    std::shared_ptr<ros::Subscriber> JoySubscriberPtr_;
    std::shared_ptr<ros::Subscriber> CmdSubscriberPtr_;
    std::mutex input_mode_mutex_;
    std::mutex command_mutex_;
    void clearVelocityCommand();
    void CmdCallBack(const geometry_msgs::Twist::ConstPtr &CmdMsg);

    // debug estimation
    ros::Publisher pub_estimated_pose;

    // joystick command
    double joy_cmd_velx = 0.0;
    double joy_cmd_velx_forward = 0.0;
    double joy_cmd_velx_backward = 0.0;
    double joy_cmd_vely = 0.0;
    double joy_cmd_velz = 0.0;

    double joy_cmd_pitch_rate = 0.0;
    double joy_cmd_roll_rate = 0.0;
    double joy_cmd_yaw_rate = 0.0;

    double joy_cmd_pitch_ang = 0.0;
    double joy_cmd_roll_ang = 0.0;
    double joy_cmd_body_height = 0.27;

    //  0 is standing, 1 is walking
    int joy_cmd_ctrl_state = 0;
    bool joy_cmd_ctrl_state_change_request = false;
    int prev_joy_cmd_ctrl_state = 0;
    bool joy_cmd_exit = false;

    bool IfLastCmdIsSpace_;

    // following cade is also in VILEOM
    // add leg kinematics
    // the leg kinematics is relative to body frame, which is the center of the robot
    // following are some parameters that defines the transformation between IMU frame(b) and robot body frame(r)
    Eigen::Vector3d p_br;
    Eigen::Matrix3d R_br;
    // for each leg, there is an offset between the body frame and the hip motor (fx, fy)
    double leg_offset_x[4] = {};
    double leg_offset_y[4] = {};
    // for each leg, there is an offset between the body frame and the hip motor (fx, fy)
    double motor_offset[4] = {};
    double upper_leg_length[4] = {};
    double lower_leg_length[4] = {};
    std::vector<Eigen::VectorXd> rho_fix_list;
    std::vector<Eigen::VectorXd> rho_opt_list;
    A1Kinematics a1_kin;
    // variables related to control
    A1CtrlStates a1_ctrl_states;
    A1RobotControl _root_control;
    A1BasicEKF a1_estimate;

    // filters
    MovingWindowFilter acc_x;
    MovingWindowFilter acc_y;
    MovingWindowFilter acc_z;
    MovingWindowFilter gyro_x;
    MovingWindowFilter gyro_y;
    MovingWindowFilter gyro_z;
    MovingWindowFilter quat_w;
    MovingWindowFilter quat_x;
    MovingWindowFilter quat_y;
    MovingWindowFilter quat_z;

    // parameters for fixed stand mode.
    std::mutex fixed_stand_mutex;
    std::atomic<bool> hasInitializedTheController{false};
    std::atomic<bool> isFixedStandMode{true};
    bool gazebo_mpc = false;
    bool auto_start_fixed_stand = false;
    bool reset_stand_pose_on_startup = false;
    enum class ResetSpawnXYState
    {
        Unconfigured,
        Valid,
        Invalid
    };
    ResetSpawnXYState reset_spawn_xy_state = ResetSpawnXYState::Unconfigured;
    std::array<double, 2> reset_spawn_xy{};
    bool fixed_stand_started = false;
    enum class MotorCommandMode
    {
        Brake,
        FixedStand,
        Gait
    };
    MotorCommandMode last_motor_command = MotorCommandMode::Brake;
    double auto_start_fixed_stand_delay = 1.5;
    bool anchor_valid = false;
    double anchor_kp = 0.0;
    double anchor_vel_max = 0.0;
    float targetJointPoseForFixedStandMode[12] = {0.0f, 0.67f, -1.3f,
                                                  0.0f, 0.67f, -1.3f,
                                                  0.0f, 0.67f, -1.3f,
                                                  0.0f, 0.67f, -1.3f};
    float startJointPoseForFixedStandMode[12];
    float stepNumForChangingToFixedStandMode;
    float currentStepPercentForFixedStandMode;
    unitree_legged_msgs::LowCmd lowCmdForFixedStandMode;
    bool startFixedStand(std::string &message);
    bool resetModelPose(bool prepare_fixed_stand, std::string &message);
    ros::ServiceServer resetStandPoseServer_;
    bool resetStandPoseCallback(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response);

    // navigation interface
    ros::ServiceServer ControlA1StateChangeServer_;
    bool ControlA1StateChangeCallback(std_srvs::Trigger::Request &req,
                                      std_srvs::Trigger::Response &res);
    ros::ServiceServer ExitA1ControlServer_;
    bool ExitA1ControlCallback(std_srvs::Trigger::Request &req,
                               std_srvs::Trigger::Response &res);
    ros::ServiceServer ChangeToNavigationModeServer_;
    bool ChangeToNavigationModeCallback(std_srvs::Trigger::Request &req,
                                        std_srvs::Trigger::Response &res);
    ros::ServiceServer ChangeToJoyModeServer_;
    bool ChangeToJoyModeCallback(std_srvs::Trigger::Request &req,
                                 std_srvs::Trigger::Response &res);

    ros::ServiceServer ChangeFixedStandModeServer_;
    bool ChangeFixedStandModeCallback(std_srvs::Trigger::Request &req,
                                      std_srvs::Trigger::Response &res);

    ros::ServiceServer initializeControllerServer_;
    bool initializeControllerCallback(std_srvs::Trigger::Request &req,
                                      std_srvs::Trigger::Response &res);
};

#endif // A1_CPP_GAZEBOA1ROS_H
