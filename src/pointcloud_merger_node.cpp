#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h> // Adicionado para o filtro Voxel

#include <map>
#include <mutex>
#include <string>
#include <vector>

using PointCloud2 = sensor_msgs::msg::PointCloud2;

class PointCloudMerger : public rclcpp::Node
{
public:
  PointCloudMerger() : Node("pointcloud_merger")
  {
    // ── Parâmetros ────────────────────────────────────────────────────────────
    this->declare_parameter<std::vector<std::string>>("input_topics", {
      "/depth_registered/frontleft/points", 
      "/depth_registered/frontright/points",
      "/depth_registered/back/points", 
      "/depth_registered/left/points",
      "/depth_registered/right/points",
      "/depth_registered/hand/points"
    });
    this->declare_parameter<std::string>("output_topic", "/spot/pointcloud/merged");
    this->declare_parameter<std::string>("output_frame", "base_link");
    this->declare_parameter<double>("publish_rate", 6.0);
    this->declare_parameter<double>("max_age_sec", 1.0);
    this->declare_parameter<double>("voxel_size", 0.05); // Resolução de 5cm por padrão

    input_topics_  = this->get_parameter("input_topics").as_string_array();
    output_frame_  = this->get_parameter("output_frame").as_string();
    max_age_       = rclcpp::Duration::from_seconds(this->get_parameter("max_age_sec").as_double());
    voxel_size_    = this->get_parameter("voxel_size").as_double();
    
    const auto output_topic   = this->get_parameter("output_topic").as_string();
    const double publish_rate = this->get_parameter("publish_rate").as_double();

    // ── TF ───────────────────────────────────────────────────────────────────
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ── Publisher ─────────────────────────────────────────────────────────────
    publisher_ = this->create_publisher<PointCloud2>(output_topic, rclcpp::SensorDataQoS());

    // ── Callback Group Isolado para o Timer ───────────────────────────────────
    timer_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    // ── Subscribers ───────────────────────────────────────────────────────────
    const rclcpp::Time start_time = this->now();
    for (const auto & topic : input_topics_) {
      latest_[topic] = nullptr;
      last_ok_time_[topic] = start_time;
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
    timer_ = this->create_wall_timer(
      period,
      std::bind(&PointCloudMerger::timer_callback, this),
      timer_cb_group_); // Associa o timer ao grupo isolado

    RCLCPP_INFO(this->get_logger(),
      "PointCloudMerger ready | output_frame: %s | rate: %.1f Hz | voxel: %.2f m | topics: %zu",
      output_frame_.c_str(), publish_rate, voxel_size_, input_topics_.size());
  }

private:
  void timer_callback()
  {
    std::map<std::string, PointCloud2::SharedPtr> local_latest;

    // 1. Escopo de Mutex super rápido: apenas copia os ponteiros e libera
    {
      std::lock_guard<std::mutex> lock(mutex_);
      local_latest = latest_; 
    }

    pcl::PointCloud<pcl::PointXYZ> merged;
    rclcpp::Time now = this->now();
    int skipped = 0;

    // 2. Processa cada nuvem
    for (const auto & topic : input_topics_) {
      const auto & msg = local_latest[topic];

      if (!msg) {
        // A source missing briefly at startup is normal; a source missing
        // for a long time silently degrades /scan (and everything
        // downstream, e.g. AMCL) with no visible signal, which cost a lot
        // of debugging time to notice. Escalate once it's clearly not a
        // startup race.
        double missing_for = (now - last_ok_time_[topic]).seconds();
        if (missing_for > 30.0) {
          RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 10000,
            "Sem mensagens de [%s] há %.0fs — publicando em modo degradado sem essa fonte",
            topic.c_str(), missing_for);
        } else {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Aguardando primeira mensagem de: %s", topic.c_str());
        }
        skipped++;
        continue;
      }

      rclcpp::Duration age = now - rclcpp::Time(msg->header.stamp);
      if (age > max_age_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "Mensagem de [%s] muito antiga (%.2f s), ignorando", topic.c_str(), age.seconds());
        skipped++;
        continue;
      }

      // Transforma para o referencial de saída
      PointCloud2 transformed;
      try {
        transformed = tf_buffer_->transform(*msg, output_frame_, tf2::durationFromSec(0.05));
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "TF falhou para [%s]: %s", topic.c_str(), ex.what());
        skipped++;
        continue;
      }

      // Converte para PCL usando um ponteiro (necessário para o VoxelGrid)
      pcl::PointCloud<pcl::PointXYZ>::Ptr tmp_ptr(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::fromROSMsg(transformed, *tmp_ptr);

      // 3. Aplica o Voxel Grid Filter para reduzir os pontos
      pcl::PointCloud<pcl::PointXYZ> tmp_filtered;
      pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
      voxel_filter.setInputCloud(tmp_ptr);
      voxel_filter.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
      voxel_filter.filter(tmp_filtered);

      last_ok_time_[topic] = now;

      // 4. Concatena a nuvem já leve e filtrada
      merged += tmp_filtered;
    }

    if (merged.empty()) return;

    // 5. Converte de volta para ROS2 e publica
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

  // ── Membros da Classe ───────────────────────────────────────────────────────
  std::vector<std::string>  input_topics_;
  std::string               output_frame_;
  rclcpp::Duration          max_age_{0, 0};
  double                    voxel_size_;

  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<PointCloud2>::SharedPtr                         publisher_;
  std::vector<rclcpp::Subscription<PointCloud2>::SharedPtr>         subscribers_;
  std::map<std::string, PointCloud2::SharedPtr>                     latest_;
  std::map<std::string, rclcpp::Time>                               last_ok_time_;
  std::mutex                                                         mutex_;
  rclcpp::TimerBase::SharedPtr                                       timer_;
  rclcpp::CallbackGroup::SharedPtr                                   timer_cb_group_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  
  // Utiliza múltiplas threads para separar o Timer dos Subscribers
  auto node = std::make_shared<PointCloudMerger>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  
  rclcpp::shutdown();
  return 0;
}