// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_ROS_MANAGER_H
#define DAS_GUI_ROS_MANAGER_H

#include <QObject>
#include <QString>
#include <ros/ros.h>
#include <memory>
#include <vector>
#include <functional>

namespace das_gui {

// ============================================================
// Forward declarations
// ============================================================

/**
 * @brief Bridge: wraps a ROS subscriber with a std::function callback.
 *
 * The callback is invoked on the ROS spinner thread and uses
 * QMetaObject::invokeMethod for queued delivery to the Qt GUI thread.
 */
template<typename MsgT>
class TopicSubscriberBridge {
public:
  using Callback = std::function<void(const boost::shared_ptr<MsgT const>&)>;

  TopicSubscriberBridge(ros::NodeHandle& nh, const std::string& topic,
                        uint32_t queue_size, Callback cb)
    : cb_(std::move(cb))
  {
    sub_ = nh.subscribe<MsgT>(topic, queue_size,
        &TopicSubscriberBridge<MsgT>::rosCallback, this);
  }

  ~TopicSubscriberBridge() {
    sub_.shutdown();
  }

private:
  void rosCallback(const boost::shared_ptr<MsgT const>& msg) {
    if (cb_) cb_(msg);
  }
  ros::Subscriber sub_;
  Callback cb_;
};

// ============================================================
// RosManager — singleton ROS node manager
// ============================================================

class RosManager : public QObject {
  Q_OBJECT

public:
  static RosManager& instance();

  void init(int argc, char** argv, const std::string& node_name = "das_gui");
  void start();
  void shutdown();

  bool isOk() const { return initialized_ && ros::ok(); }
  ros::NodeHandle& nh() { return nh_; }
  ros::NodeHandle& private_nh() { return private_nh_; }

  /**
   * @brief Subscribe to a ROS topic with queued Qt delivery.
   *
   * Usage:
   *   RosManager::instance().subscribe<sensor_msgs::Imu>(
   *       "/FOGimu", 100, &FogImuPanel::onImuData, this);
   */
  template<typename MsgT, typename ReceiverT>
  ros::Subscriber subscribe(
      const std::string& topic,
      uint32_t queue_size,
      void (ReceiverT::*method)(const boost::shared_ptr<MsgT const>&),
      ReceiverT* receiver);

  template<typename SrvT>
  ros::ServiceClient serviceClient(const std::string& service,
                                   bool persistent = false);

signals:
  void rosShutdown();

private:
  RosManager();
  ~RosManager();
  RosManager(const RosManager&) = delete;
  RosManager& operator=(const RosManager&) = delete;

  // Type-erased base for bridge cleanup
  struct BridgeBase { virtual ~BridgeBase() = default; };
  template<typename MsgT>
  struct TypedBridge : BridgeBase {
    TopicSubscriberBridge<MsgT>* ptr;
    explicit TypedBridge(TopicSubscriberBridge<MsgT>* p) : ptr(p) {}
    ~TypedBridge() { delete ptr; }
  };

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::unique_ptr<ros::AsyncSpinner> spinner_;
  bool initialized_ = false;
  std::vector<std::unique_ptr<BridgeBase>> bridges_;
};

// ============================================================
// Template implementations
// ============================================================

template<typename MsgT, typename ReceiverT>
ros::Subscriber RosManager::subscribe(
    const std::string& topic,
    uint32_t queue_size,
    void (ReceiverT::*method)(const boost::shared_ptr<MsgT const>&),
    ReceiverT* receiver)
{
  auto callback = [receiver, method](const boost::shared_ptr<MsgT const>& msg) {
    QMetaObject::invokeMethod(receiver, [receiver, method, msg]() {
      (receiver->*method)(msg);
    }, Qt::QueuedConnection);
  };

  auto* bridge = new TopicSubscriberBridge<MsgT>(
      nh_, topic, queue_size, std::move(callback));
  bridges_.push_back(std::make_unique<TypedBridge<MsgT>>(bridge));
  return ros::Subscriber();  // Ownership held by TypedBridge
}

template<typename SrvT>
ros::ServiceClient RosManager::serviceClient(const std::string& service,
                                              bool persistent) {
  return nh_.serviceClient<SrvT>(service, persistent);
}

}  // namespace das_gui

#endif  // DAS_GUI_ROS_MANAGER_H
