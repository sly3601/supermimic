#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <string>

namespace gazebo {
class GazeboTrimContact final : public ModelPlugin {
public:
    ~GazeboTrimContact() override {
        update_.reset();
        transport_subscription_.reset();
        if (!filter_.empty() && world_->Physics() && world_->Physics()->GetContactManager())
            world_->Physics()->GetContactManager()->RemoveFilter(filter_);
    }

    void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
        model_ = model;
        world_ = model_->GetWorld();
        node_ = gazebo_ros::Node::Get(sdf);
        constexpr std::array<const char*, 4> legs{"FR", "FL", "RR", "RL"};
        for (std::size_t i = 0; i < legs.size(); ++i) {
            const std::string leg(legs[i]);
            const std::string foot = leg + "_foot";
            // Classic's URDF converter lumps the fixed foot collision into the calf.
            const std::string merged = leg + "_calf_fixed_joint_lump__" + foot + "_collision_1";
            for (const auto& link : model_->GetLinks()) {
                for (const auto& collision : link->GetCollisions()) {
                    if (link->GetName() == foot || collision->GetName() == merged)
                        feet_[i] = collision;
                }
            }
            if (!feet_[i]) {
                RCLCPP_ERROR(node_->get_logger(), "姿态微调试验：未找到 Gazebo 足底碰撞体 %s", foot.c_str());
                return;
            }
        }

        auto* manager = world_->Physics()->GetContactManager();
        std::map<std::string, physics::CollisionPtr> filter_collisions;
        for (const auto& foot : feet_) filter_collisions.emplace(foot->GetScopedName(), foot);
        const std::string filter = "sysu219_trim_" + std::to_string(model_->GetId());
        const auto topic = manager->CreateFilter(filter, filter_collisions);
        if (topic.empty()) {
            RCLCPP_ERROR(node_->get_logger(), "姿态微调试验：无法建立 Gazebo 足底接触过滤器。");
            return;
        }
        filter_ = filter;
        transport_.reset(new transport::Node());
        transport_->Init(world_->Name());
        // A scoped subscriber requests contacts for these foot collisions only.
        transport_subscription_ = transport_->Subscribe(topic, &GazeboTrimContact::activateContacts, this);
        publisher_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/sysu219/gazebo_trim_contacts", rclcpp::QoS(1).best_effort());
        message_.data.resize(5);
        update_ = event::Events::ConnectWorldUpdateEnd([this] { publish(); });
    }

private:
    void activateContacts(ConstContactsPtr&) {}

    void publish() {
        const auto now = world_->SimTime();
        const auto stamp = static_cast<std::int64_t>(now.sec) * 1000000000 + now.nsec;
        if (last_stamp_ >= 0 && stamp >= last_stamp_ && stamp - last_stamp_ < 4000000) return;
        auto* manager = world_->Physics()->GetContactManager();
        if (!manager->NeverDropContacts() && !manager->SubscribersConnected(feet_[0].get(), feet_[1].get())) return;
        last_stamp_ = stamp;
        message_.data[0] = now.Double();
        std::fill(message_.data.begin() + 1, message_.data.end(), 0.0);
        const auto& contacts = manager->GetContacts();
        const auto count = std::min<std::size_t>(manager->GetContactCount(), contacts.size());
        for (std::size_t i = 0; i < count; ++i) {
            const auto* contact = contacts[i];
            if (!contact || contact->count <= 0 || !contact->collision1 || !contact->collision2) continue;
            for (std::size_t leg = 0; leg < feet_.size(); ++leg) {
                const bool first = contact->collision1 == feet_[leg].get();
                const bool second = contact->collision2 == feet_[leg].get();
                if (!first && !second) continue;
                const auto* other = first ? contact->collision2 : contact->collision1;
                if (other->GetLink()->GetModel() != model_) message_.data[leg + 1] = 1.0;
            }
        }
        publisher_->publish(message_);
    }

    physics::ModelPtr model_;
    physics::WorldPtr world_;
    std::array<physics::CollisionPtr, 4> feet_;
    std::string filter_;
    transport::NodePtr transport_;
    transport::SubscriberPtr transport_subscription_;
    gazebo_ros::Node::SharedPtr node_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_;
    std_msgs::msg::Float64MultiArray message_;
    event::ConnectionPtr update_;
    std::int64_t last_stamp_ = -1;
};

GZ_REGISTER_MODEL_PLUGIN(GazeboTrimContact)
} // namespace gazebo
