#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

using PointCloud2 = sensor_msgs::msg::PointCloud2;

// Cache de mensagens por tópico — guarda as últimas N mensagens
// para encontrar o melhor par de timestamps (approximate sync manual)
static constexpr size_t CACHE_SIZE = 10;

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
    // Janela máxima de diferença de tempo entre as nuvens (approximate sync)
    this->declare_parameter<double>("approx_sync_slop_sec", 0.7);

    input_topics_ = this->get_parameter("input_topics").as_string_array();
    output_frame_ = this->get_parameter("output_frame").as_string();
    slop_         = rclcpp::Duration::from_seconds(
      this->get_parameter("approx_sync_slop_sec").as_double());
    const auto output_topic = this->get_parameter("output_topic").as_string();

    // ── TF ───────────────────────────────────────────────────────────────────
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ── Publisher ─────────────────────────────────────────────────────────────
    publisher_ = this->create_publisher<PointCloud2>(
      output_topic, rclcpp::SensorDataQoS());

    // ── Subscribers — um por tópico, cache próprio ────────────────────────────
    for (const auto & topic : input_topics_) {
      cache_[topic] = {};
      subscribers_.push_back(
        this->create_subscription<PointCloud2>(
          topic,
          rclcpp::SensorDataQoS(),
          [this, topic](const PointCloud2::SharedPtr msg) {
            this->cloud_callback(topic, msg);
          }));
      RCLCPP_INFO(this->get_logger(), "Subscribed to: %s", topic.c_str());
    }

    RCLCPP_INFO(this->get_logger(),
      "PointCloudMerger ready | output_frame: %s | slop: %.3f s | topics: %zu",
      output_frame_.c_str(),
      this->get_parameter("approx_sync_slop_sec").as_double(),
      input_topics_.size());
  }

private:
  // ── Callback ───────────────────────────────────────────────────────────────
  void cloud_callback(const std::string & topic, const PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    // Insere no cache e limita o tamanho
    auto & q = cache_[topic];
    q.push_back(msg);
    if (q.size() > CACHE_SIZE) q.pop_front();

    try_sync_and_publish();
  }

  // ── Approximate Sync manual para N tópicos ────────────────────────────────
  // Estratégia: usa o timestamp da mensagem mais recente que chegou como
  // "pivot" e busca, em cada cache, a mensagem mais próxima desse pivot.
  // Se todas estiverem dentro do slop, publica.
  void try_sync_and_publish()
  {
    // Pivot = timestamp mais ANTIGO entre as mensagens mais recentes de cada cache.
    // Isso minimiza o diff máximo, igual à estratégia do message_filters::ApproximateTime.
    rclcpp::Time pivot{std::numeric_limits<int32_t>::max(), 0, RCL_ROS_TIME};
    for (const auto & topic : input_topics_) {
      const auto & q = cache_[topic];
      if (q.empty()) return;                 // algum tópico ainda não chegou
      rclcpp::Time t(q.back()->header.stamp);
      if (t < pivot) pivot = t;
    }

    // Para cada tópico, pega a mensagem com timestamp mais próximo do pivot
    std::map<std::string, PointCloud2::SharedPtr> chosen;
    for (const auto & topic : input_topics_) {
      PointCloud2::SharedPtr best = nullptr;
      rclcpp::Duration best_diff = rclcpp::Duration::from_seconds(1e9);

      for (const auto & msg : cache_[topic]) {
        rclcpp::Duration diff =
          rclcpp::Duration::from_nanoseconds(
            std::abs((pivot - rclcpp::Time(msg->header.stamp)).nanoseconds()));
        if (diff < best_diff) {
          best_diff = diff;
          best = msg;
        }
      }

      // Rejeita se fora do slop — loga qual tópico está atrasando
      if (best_diff > slop_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "[approx_sync] rejeitado: [%s] diff=%.3f s > slop=%.3f s",
          topic.c_str(), best_diff.seconds(), slop_.seconds());
        return;
      }
      chosen[topic] = best;
    }

    // ── Transforma e concatena ────────────────────────────────────────────────
    pcl::PointCloud<pcl::PointXYZ> merged;

    for (const auto & topic : input_topics_) {
      PointCloud2 transformed;
      try {
        transformed = tf_buffer_->transform(
          *chosen[topic], output_frame_, tf2::durationFromSec(0.05));
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "TF falhou para [%s]: %s", topic.c_str(), ex.what());
        return;
      }
      pcl::PointCloud<pcl::PointXYZ> tmp;
      pcl::fromROSMsg(transformed, tmp);
      merged += tmp;
    }

    // ── Publica ───────────────────────────────────────────────────────────────
    PointCloud2 out;
    pcl::toROSMsg(merged, out);
    out.header.stamp    = pivot;
    out.header.frame_id = output_frame_;
    publisher_->publish(out);

    RCLCPP_DEBUG(this->get_logger(),
      "Publicado: %zu pontos | stamp=%.3f",
      merged.size(), pivot.seconds());

    // Remove do cache apenas as mensagens mais antigas que as escolhidas,
    // mantendo as mais recentes para o próximo ciclo de sync
    for (const auto & topic : input_topics_) {
      auto & q = cache_[topic];
      const rclcpp::Time chosen_stamp(chosen[topic]->header.stamp);
      // Remove todas as mensagens com timestamp <= ao escolhido
      while (!q.empty() &&
             rclcpp::Time(q.front()->header.stamp) <= chosen_stamp)
      {
        q.pop_front();
      }
    }
  }

  // ── Membros ───────────────────────────────────────────────────────────────
  std::vector<std::string> input_topics_;
  std::string              output_frame_;
  rclcpp::Duration         slop_{0, 0};

  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<PointCloud2>::SharedPtr                               publisher_;
  std::vector<rclcpp::Subscription<PointCloud2>::SharedPtr>               subscribers_;
  std::map<std::string, std::deque<PointCloud2::SharedPtr>>               cache_;
  std::mutex                                                               mutex_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudMerger>());
  rclcpp::shutdown();
  return 0;
}