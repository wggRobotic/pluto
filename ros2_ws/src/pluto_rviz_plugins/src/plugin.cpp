#include "pluto_rviz_plugins/plugin.hpp"

#include <pluginlib/class_list_macros.hpp>

namespace pluto_rviz_plugins
{

void PlutoDisplay::onInitialize()
{
    rviz_common::Display::onInitialize();

    sw_trajs.base_link_name = std::make_unique<rviz_common::properties::StringProperty>("base link name", "base_link", "Name of the base world link", this);

    auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();

    walk_system_time_sub = node->create_subscription<std_msgs::msg::Float64>(
        "debug/walk_system_time", 1, [this](std_msgs::msg::Float64::ConstSharedPtr msg) { walk_system_time.store(msg->data);}
    );
    
    ground_forces.prop_group = std::make_unique<rviz_common::properties::Property>("Ground Forces", QVariant(), "Settings for ground reaction force visualizations", this);
    ground_forces.show = std::make_unique<rviz_common::properties::BoolProperty>("show", true, "Display planned foot swing trajectories", ground_forces.prop_group.get());
    ground_forces.size = std::make_unique<rviz_common::properties::FloatProperty>("size", 0.001, "Size of the planned swing trajectory lines", ground_forces.prop_group.get());

    for (uint32_t i = 0; i < 4; i++) ground_forces.arrows[i] = std::make_unique<rviz_rendering::Arrow>(scene_manager_, scene_node_);

    ground_forces.sub = node->create_subscription<geometry_msgs::msg::PoseArray>(
        "debug/mpc/ground_forces", 1, [this](geometry_msgs::msg::PoseArray::ConstSharedPtr msg)
        {
            std::unique_lock<std::mutex> lock(ground_forces.mutex);
            ground_forces.msg = msg;
        }
    );

    sw_trajs.prop_group = std::make_unique<rviz_common::properties::Property>("Swing Trajectories", QVariant(),"Settings for swing trajectory visualizations", this);
    sw_trajs.show = std::make_unique<rviz_common::properties::BoolProperty>("show", true, "Display planned foot swing trajectories", sw_trajs.prop_group.get());
    sw_trajs.size = std::make_unique<rviz_common::properties::FloatProperty>("linewidth", 0.001, "Size of the planned swing trajectory lines", sw_trajs.prop_group.get());
    sw_trajs.color = std::make_unique<rviz_common::properties::ColorProperty>("color", QColor(36, 64, 142), "Color of the planned swing trajectory lines", sw_trajs.prop_group.get());
    sw_trajs.clear_delay = std::make_unique<rviz_common::properties::FloatProperty>("clear delay", 0.5, "Time a trajectory is shown after it's already finishes", sw_trajs.prop_group.get());

    std::string swing_topics[] = {"FL", "FR", "BL", "BR"}; 
    for (uint32_t i = 0; i <4; i++)
    {
        sw_trajs.lines[i] = std::make_unique<rviz_rendering::BillboardLine>(scene_manager_, scene_node_);

        sw_trajs.subs[i] = node->create_subscription<nav_msgs::msg::Path>(
            "debug/swing_paths/"+swing_topics[i], 1, [this, i](nav_msgs::msg::Path::ConstSharedPtr msg)
            {
                std::shared_lock<std::shared_mutex> lock(sw_trajs.mutex);
                sw_trajs.msgs[i] = msg;
            }
        );
    }

}

void PlutoDisplay::update(float wall_dt, float ros_dt)
{
    {
        std::unique_lock<std::mutex> lock(ground_forces.mutex);

        double size = ground_forces.size->getFloat();
        if (ground_forces.msg) if (ground_forces.msg->poses.size() == 4) for (uint32_t i = 0; i < 4; i++)
        {
            auto& vec = ground_forces.msg->poses[i].position;
            double length = sqrt(vec.x*vec.x + vec.y*vec.y + vec.z*vec.z);

            ground_forces.arrows[i]->set(length - 2.0*size, size, size, 2.0*size);
        }
    }

    {
        std::unique_lock<std::shared_mutex> lock(sw_trajs.mutex);

        for (uint32_t i = 0; i < 4; i++)
        {
            sw_trajs.lines[i]->clear();

            sw_trajs.lines[i]->setLineWidth(sw_trajs.size->getFloat());
            QColor color = sw_trajs.color->getColor();
            sw_trajs.lines[i]->setColor(color.redF(), color.greenF(), color.blueF(), 1.0);

            if (
                sw_trajs.msgs[i] &&
                sw_trajs.show->getBool() &&
                walk_system_time.load() < rclcpp::Time(sw_trajs.msgs[i]->poses.back().header.stamp).seconds() + sw_trajs.clear_delay->getFloat()
            ) for (auto& pose : sw_trajs.msgs[i]->poses)
                sw_trajs.lines[i]->addPoint(Ogre::Vector3(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z));
        }   
    }

    std_msgs::msg::Header header;
    header.frame_id = sw_trajs.base_link_name->getStdString();
    header.stamp.nanosec = 0; header.stamp.sec = 0;

    Ogre::Vector3 position;
    Ogre::Quaternion orientation;

    if (!context_->getFrameManager()->getTransform(header, position, orientation)) return;

    scene_node_->setPosition(position);
    scene_node_->setOrientation(orientation);
}

void PlutoDisplay::onEnable()
{
}

void PlutoDisplay::onDisable()
{

}

}

PLUGINLIB_EXPORT_CLASS(pluto_rviz_plugins::PlutoDisplay, rviz_common::Display)