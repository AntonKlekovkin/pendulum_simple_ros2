#include <memory>
#include <string>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace gz_ros2_pendulum
{

    class PendulumControllerPlugin : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate, public gz::sim::ISystemPostUpdate
    {
        private:

            // Переменные
            std::shared_ptr<rclcpp::Node> node_;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr cmdSub_;
            rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr statePub_;

            gz::sim::Entity modelEntity_{gz::sim::kNullEntity};  
            gz::sim::Entity jointEntity_{gz::sim::kNullEntity};  
            std::string jointName_ = "pendulum_joint";

            double desiredTorque_ = 0.0;
            double currentPosition_ = 0.0;
            double currentVelocity_ = 0.0;

            std::string torque_topic_name = "pendulum_torque";
            std::string state_topic_name = "pendulum_state";

            // методы
            void TorqueCallback(const std_msgs::msg::Float64::SharedPtr msg)
            {
                desiredTorque_ = msg->data;
            }

            void PublishState()
            {
                sensor_msgs::msg::JointState stateMsg;
                stateMsg.header.stamp = node_->now();
                stateMsg.name.push_back(jointName_);  
                stateMsg.position.push_back(currentPosition_);
                stateMsg.velocity.push_back(currentVelocity_);
                stateMsg.effort.push_back(desiredTorque_);

                statePub_->publish(stateMsg);
            }

            // Ленивый поиск joint
            bool FindJoint(gz::sim::EntityComponentManager &_ecm)
            {
                if (jointEntity_ != gz::sim::kNullEntity && _ecm.HasEntity(jointEntity_))
                    return true;

                if (modelEntity_ == gz::sim::kNullEntity || !_ecm.HasEntity(modelEntity_))
                    return false;

                gz::sim::Model model(modelEntity_);
                jointEntity_ = model.JointByName(_ecm, jointName_);
                
                if (jointEntity_ != gz::sim::kNullEntity)
                {
                    gzmsg << "PendulumControllerPlugin: Found joint '" << jointName_ << "'" << std::endl;
                    
                    // Создаем компоненты для чтения, если их нет
                    if (!_ecm.Component<gz::sim::components::JointPosition>(jointEntity_))
                        _ecm.CreateComponent(jointEntity_, gz::sim::components::JointPosition());
                    
                    if (!_ecm.Component<gz::sim::components::JointVelocity>(jointEntity_))
                        _ecm.CreateComponent(jointEntity_, gz::sim::components::JointVelocity());
                }
                
                return jointEntity_ != gz::sim::kNullEntity;
            }

        public:
            PendulumControllerPlugin() = default;
            ~PendulumControllerPlugin() override = default;

            void Configure(const gz::sim::Entity &_entity,
                        const std::shared_ptr<const sdf::Element> &_sdf,
                        gz::sim::EntityComponentManager &_ecm,
                        gz::sim::EventManager &_eventMgr) override
            {
                               
                // Получаем модель
                gz::sim::Model model(_entity);
                if (!model.Valid(_ecm))
                {
                    gzerr << "PendulumControllerPlugin: Model is invalid.\n";
                    return;
                }

                modelEntity_ = _entity;  
                                
                // Пытаемся найти joint сразу
                FindJoint(_ecm);  

                // Инициализируем ROS2
                if (!rclcpp::ok())
                {
                    rclcpp::init(0, nullptr);
                }
                
                node_ = std::make_shared<rclcpp::Node>("pendulum_plugin");

                // Подписываемся на команду момента
                cmdSub_ = node_->create_subscription<std_msgs::msg::Float64>(torque_topic_name, 10, 
                    std::bind(&PendulumControllerPlugin::TorqueCallback, this, std::placeholders::_1));

                // Публикуем состояние
                statePub_ = node_->create_publisher<sensor_msgs::msg::JointState>(state_topic_name, 10);

                gzmsg << "PendulumControllerPlugin initialized successfully." << std::endl;
            }

            void PreUpdate(const gz::sim::UpdateInfo &_info,
                        gz::sim::EntityComponentManager &_ecm) override
            {
                if (_info.paused)  // ← ДОБАВЛЕНО
                    return;

                // Проверяем, что joint готов
                if (!FindJoint(_ecm))
                    return;

                // Применяем момент 
                if (jointEntity_ && rclcpp::ok())
                {
                    auto forceCmd = _ecm.Component<gz::sim::components::JointForceCmd>(jointEntity_);
                    if (!forceCmd)
                    {
                        _ecm.CreateComponent(jointEntity_, gz::sim::components::JointForceCmd({desiredTorque_}) );                        
                    }
                    else
                    {
                        forceCmd->Data()[0] = desiredTorque_;                        
                    }
                }

                // Обрабатываем ROS2 сообщения
                if (node_ && rclcpp::ok())
                {
                    rclcpp::spin_some(node_);
                }
            }

            void PostUpdate(const gz::sim::UpdateInfo &_info,
                            const gz::sim::EntityComponentManager &_ecm) override
            {
                if (_info.paused)  
                    return;

                // Проверяем, что joint существует
                if (jointEntity_ == gz::sim::kNullEntity || !_ecm.HasEntity(jointEntity_))
                    return;

                // Читаем состояние после обновления физики
                if (jointEntity_)
                {
                    auto posComp = _ecm.Component<gz::sim::components::JointPosition>(jointEntity_);
                    auto velComp = _ecm.Component<gz::sim::components::JointVelocity>(jointEntity_);
                    
                    if (posComp && !posComp->Data().empty())
                    {
                        currentPosition_ = posComp->Data()[0];
                    }
                    
                    if (velComp && !velComp->Data().empty())
                    {
                        currentVelocity_ = velComp->Data()[0];
                    }
                }

                PublishState();
            }
    };
} // namespace gz_ros2_pendulum

GZ_ADD_PLUGIN(
    gz_ros2_pendulum::PendulumControllerPlugin,
    gz::sim::System,
    gz_ros2_pendulum::PendulumControllerPlugin::ISystemConfigure,
    gz_ros2_pendulum::PendulumControllerPlugin::ISystemPreUpdate,
    gz_ros2_pendulum::PendulumControllerPlugin::ISystemPostUpdate
)

GZ_ADD_PLUGIN_ALIAS(
    gz_ros2_pendulum::PendulumControllerPlugin,
    "gz_ros2_pendulum::PendulumControllerPlugin"
)