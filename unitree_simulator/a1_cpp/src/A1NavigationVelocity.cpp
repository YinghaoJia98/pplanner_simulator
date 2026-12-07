#include <cmath>

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <sensor_msgs/Joy.h>

#include "A1Params.h"

class A1NavigationVelocity
{
public:
    bool start()
    {
        ros::NodeHandle parameters("~");
        double joy_timeout, planner_timeout;
        parameters.param("joy_timeout", joy_timeout, 0.35);
        parameters.param("planner_timeout", planner_timeout, 0.5);
        if (!std::isfinite(joy_timeout) || joy_timeout <= 0.0 ||
            !std::isfinite(planner_timeout) || planner_timeout <= 0.0)
        {
            ROS_ERROR("Velocity timeouts must be finite and positive");
            return false;
        }
        joy_timeout_ = ros::WallDuration(joy_timeout);
        planner_timeout_ = ros::WallDuration(planner_timeout);

        command_publisher_ = node_.advertise<geometry_msgs::Twist>("/GazeboA1Control/Cmd_Vel", 1);
        native_joy_publisher_ = node_.advertise<sensor_msgs::Joy>("/joy", 1);
        joy_subscriber_ = node_.subscribe("/a1/navigation/joy_driver", 1, &A1NavigationVelocity::receiveJoy, this);
        planner_subscriber_ = node_.subscribe("/a1/navigation/planner_cmd_vel", 1, &A1NavigationVelocity::receivePlanner, this);
        timer_ = node_.createSteadyTimer(ros::WallDuration(0.02), &A1NavigationVelocity::tick, this);
        return true;
    }

private:
    struct Input
    {
        geometry_msgs::Twist command;
        ros::SteadyTime expires;
    };

    void receiveJoy(const sensor_msgs::Joy::ConstPtr &message)
    {
        const auto &axes = message->axes;
        const ros::SteadyTime now = ros::SteadyTime::now();
        if (axes.size() <= 3 || !std::isfinite(axes[3]) ||
            !std::isfinite(axes[2]) || !std::isfinite(axes[0]))
        {
            joy_.expires = now;
            publishSelection(now);
            return;
        }

        // Relay state changes to native Joy mode without repeating held gait buttons.
        if (axes.size() >= 8 && message->buttons.size() >= 5 &&
            (!last_native_joy_ || axes != last_native_joy_->axes || message->buttons != last_native_joy_->buttons))
        {
            native_joy_publisher_.publish(message);
            last_native_joy_ = message;
        }

        joy_.command.linear.x = axes[3] * JOY_CMD_VELX_MAX;
        joy_.command.linear.y = axes[2] * JOY_CMD_VELY_MAX;
        joy_.command.angular.z = axes[0] * JOY_CMD_YAW_MAX;
        joy_.expires = now + joy_timeout_;
        publishSelection(now);
    }

    void receivePlanner(const ros::MessageEvent<geometry_msgs::Twist const> &event)
    {
        const ros::SteadyTime now = ros::SteadyTime::now();
        const auto &connection = event.getConnectionHeaderPtr();
        if (connection && connection != planner_connection_)
        {
            planner_connection_ = connection;
            const auto latching = connection->find("latching");
            if (latching != connection->end() && latching->second == "1")
            {
                // The first packet on a latched connection may predate the selector.
                planner_.expires = now;
                publishSelection(now);
                return;
            }
        }

        const auto &command = *event.getMessage();
        if (std::isfinite(command.linear.x) && std::isfinite(command.linear.y) && std::isfinite(command.linear.z) &&
            std::isfinite(command.angular.x) && std::isfinite(command.angular.y) && std::isfinite(command.angular.z))
        {
            planner_.command = command;
            planner_.expires = now + planner_timeout_;
        }
        else
        {
            planner_.expires = now;
        }
        publishSelection(now);
    }

    void tick(const ros::SteadyTimerEvent &)
    {
        const ros::SteadyTime now = ros::SteadyTime::now();
        if (now >= joy_.expires)
            last_native_joy_.reset();
        publishSelection(now, true);
    }

    void publishSelection(const ros::SteadyTime &now, bool refresh = false)
    {
        const auto &joy = joy_.command;
        const geometry_msgs::Twist *selected = &zero_;
        if (now < joy_.expires && (joy.linear.x != 0 || joy.linear.y != 0 || joy.angular.z != 0))
            selected = &joy;
        else if (now < planner_.expires)
            selected = &planner_.command;

        if (refresh || *selected != last_published_)
        {
            command_publisher_.publish(*selected);
            last_published_ = *selected;
        }
    }

    ros::NodeHandle node_;
    ros::Publisher command_publisher_, native_joy_publisher_;
    ros::Subscriber joy_subscriber_, planner_subscriber_;
    ros::SteadyTimer timer_;
    ros::WallDuration joy_timeout_, planner_timeout_;
    Input joy_, planner_;
    const geometry_msgs::Twist zero_;
    geometry_msgs::Twist last_published_;
    sensor_msgs::Joy::ConstPtr last_native_joy_;
    boost::shared_ptr<ros::M_string> planner_connection_;
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "a1_navigation_velocity");
    A1NavigationVelocity selector;
    if (!selector.start())
        return 1;
    ros::spin();
    return 0;
}
