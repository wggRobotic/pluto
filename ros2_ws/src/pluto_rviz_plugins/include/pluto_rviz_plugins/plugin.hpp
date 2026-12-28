#pragma once

#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>

#include <rviz_rendering/objects/billboard_line.hpp>
#include <rviz_rendering/objects/arrow.hpp>

#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>

#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/float64.hpp>

#include <OgreSceneNode.h>
#include <OgreVector3.h>
#include <OgreQuaternion.h>

namespace pluto_rviz_plugins
{
  
class PlutoDisplay : public rviz_common::Display
{
    Q_OBJECT

public:
    virtual void onInitialize() override;

    virtual void onEnable() override;
    virtual void onDisable() override;

    virtual void update(float wall_dt, float ros_dt) override;

    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr walk_system_time_sub;
    std::atomic<double> walk_system_time{0};

    struct
    {
        std::mutex mutex;
        rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr sub;
        geometry_msgs::msg::PoseArray::ConstSharedPtr msg;
        std::unique_ptr<rviz_rendering::Arrow> arrows[4];

        std::unique_ptr<rviz_common::properties::Property> prop_group;
        std::unique_ptr<rviz_common::properties::BoolProperty> show;
        std::unique_ptr<rviz_common::properties::FloatProperty> size;
    } ground_forces;

    struct
    {
        std::shared_mutex mutex;
        rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subs[4];
        nav_msgs::msg::Path::ConstSharedPtr msgs[4];
        std::unique_ptr<rviz_rendering::BillboardLine> lines[4];

        std::unique_ptr<rviz_common::properties::Property> prop_group;
        std::unique_ptr<rviz_common::properties::BoolProperty> show;
        std::unique_ptr<rviz_common::properties::FloatProperty> size, clear_delay;
        std::unique_ptr<rviz_common::properties::ColorProperty> color;
        std::unique_ptr<rviz_common::properties::StringProperty> base_link_name;
    } sw_trajs;
};

}