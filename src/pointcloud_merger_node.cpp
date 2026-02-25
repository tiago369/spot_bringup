#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <map>
#include <mutex>
#include <string>
#include <vector>

using PointCloud2 = sensor_msgs::msg::PointCloud2;

// Estratégia: latest-message
// Cada subscriber guarda sempre a mensagem mais recente.
// Um timer dispara à frequência desejada e publica a concatenação
// das últimas mensagens de cada tópico, transformadas via TF.
// Não há sincronização de timestamps — simples e robusto para
// sensores com jitter alto como câmeras de profundidade.

class PointCloudMerger : public rclcpp::Node
{
public:
  PointCloudMerger() : Node("pointcloud_merger")
  {
    // ── Parâmetros ────────────────────────────────────────────────────────────
    this->declare_parameter<std::vector<std::string>>("input_topics", {
      "/lidar_0/points", "/lidar_1/points",
      "/lidar_2/points", "/lidar_3/points",
    });
    this->declare_parameter<std::string>("output_topic", "/points_merged");
    this->declare_parameter<std::string>("output_frame", "base_link");
    // Frequência de publicação da nuvem merged (Hz)
    this->declare_parameter<double>("publish_rate", 6.0);
    // Tempo máximo que uma mensagem pode ficar "velha" antes de ser ignorada (0 = desabilitado)
    this->declare_parameter<double>("max_age_sec", 1.0);

    input_topics_  = this->get_parameter("input_topics").as_string_array();
    output_frame_  = this->get_parameter("output_frame").as_string();
    max_age_       = rclcpp::Duration::from_seconds(
      this->get_parameter("max_age_sec").as_double());
    const auto output_topic   = this->get_parameter("output_topic").as_string();
    const double publish_rate = this->get_parameter("publish_rate").as_double();

    // ── TF ───────────────────────────────────────────────────────────────────
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ── Publisher ─────────────────────────────────────────────────────────────
    publisher_ = this->create_publisher<PointCloud2>(
      output_topic, rclcpp::SensorDataQoS());

    // ── Subscribers — um por tópico, guarda apenas a última mensagem ──────────
    for (const auto & topic : input_topics_) {
      latest_[topic] = nullptr;
      subscribers_.push_back(
        this->create_subscription<PointCloud2>(
          topic,
          rclcpp::SensorDataQoS(),
          [this, topic](const PointCloud2::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_[topic] = msg;
          }));
      RCLCPP_INFO(this->get_logger(), "Subscribed to: %s", topic.c_str());
    }

    // ── Timer de publicação ───────────────────────────────────────────────────
    auto period = std::chrono::duration<double>(1.0 / publish_rate);
    timer_ = this->create_wall_timer(period,
      std::bind(&PointCloudMerger::timer_callback, this));

    RCLCPP_INFO(this->get_logger(),
      "PointCloudMerger ready | output_frame: %s | rate: %.1f Hz | topics: %zu",
      output_frame_.c_str(), publish_rate, input_topics_.size());
  }

private:
  void timer_callback()
  {
    std::lock_guard<std::mutex> lock(mutex_);

    pcl::PointCloud<pcl::PointXYZ> merged;
    rclcpp::Time now = this->now();
    int skipped = 0;

    for (const auto & topic : input_topics_) {
      const auto & msg = latest_[topic];

      // Ainda não recebeu nenhuma mensagem desse tópico
      if (!msg) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "Aguardando primeira mensagem de: %s", topic.c_str());
        skipped++;
        continue;
      }

      // Mensagem muito antiga
      rclcpp::Duration age = now - rclcpp::Time(msg->header.stamp);
      if (age > max_age_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "Mensagem de [%s] muito antiga (%.2f s), ignorando", topic.c_str(), age.seconds());
        skipped++;
        continue;
      }

      // Transforma para output_frame via TF
      PointCloud2 transformed;
      try {
        transformed = tf_buffer_->transform(*msg, output_frame_,
                                            tf2::durationFromSec(0.05));
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "TF falhou para [%s]: %s", topic.c_str(), ex.what());
        skipped++;
        continue;
      }

      pcl::PointCloud<pcl::PointXYZ> tmp;
      pcl::fromROSMsg(transformed, tmp);
      merged += tmp;
    }

    if (merged.empty()) return;

    PointCloud2 out;
    pcl::toROSMsg(merged, out);
    out.header.stamp    = now;
    out.header.frame_id = output_frame_;
    publisher_->publish(out);

    if (skipped > 0) {
      RCLCPP_DEBUG(this->get_logger(),
        "Publicado com %d/%zu tópicos ignorados", skipped, input_topics_.size());
    }
  }

  // ── Membros ───────────────────────────────────────────────────────────────
  std::vector<std::string>  input_topics_;
  std::string               output_frame_;
  rclcpp::Duration          max_age_{0, 0};

  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<PointCloud2>::SharedPtr                         publisher_;
  std::vector<rclcpp::Subscription<PointCloud2>::SharedPtr>         subscribers_;
  std::map<std::string, PointCloud2::SharedPtr>                     latest_;
  std::mutex                                                         mutex_;
  rclcpp::TimerBase::SharedPtr                                       timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudMerger>());
  rclcpp::shutdown();
  return 0;
}
