#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "ros2_runtime.hpp"

namespace gazebo
{

namespace
{

std::string ExtractJsonString(const std::string & json, const std::string & key, const std::string & def)
{
  std::regex re("\"" + key + "\"\\s*:\\s*\"([^\"]*)\"");
  std::smatch m;
  if (std::regex_search(json, m, re) && m.size() > 1) {
    return m[1].str();
  }
  return def;
}

double ExtractJsonDouble(const std::string & json, const std::string & key, double def)
{
  std::regex re("\"" + key + "\"\\s*:\\s*([-+]?[0-9]*\\.?[0-9]+(?:[eE][-+]?[0-9]+)?)");
  std::smatch m;
  if (std::regex_search(json, m, re) && m.size() > 1) {
    try {
      return std::stod(m[1].str());
    } catch (...) {
      return def;
    }
  }
  return def;
}

bool ExtractJsonBool(const std::string & json, const std::string & key, bool def)
{
  std::regex re("\"" + key + "\"\\s*:\\s*(true|false)");
  std::smatch m;
  if (std::regex_search(json, m, re) && m.size() > 1) {
    return m[1].str() == "true";
  }
  return def;
}

bool StartsWith(const std::string & s, const std::string & prefix)
{
  return s.size() >= prefix.size() && s.compare(0, prefix.size(), prefix) == 0;
}

std::string StripXmlBlock(const std::string & xml, const std::string & open_tag_substr, const std::string & close_tag)
{
  const auto start_pos = xml.find(open_tag_substr);
  if (start_pos == std::string::npos) {
    return xml;
  }
  const auto end_pos = xml.find(close_tag, start_pos);
  if (end_pos == std::string::npos) {
    return xml;
  }
  return xml.substr(0, start_pos) + xml.substr(end_pos + close_tag.size());
}

}  // namespace

class SimSpawnerPlugin : public WorldPlugin
{
public:
  SimSpawnerPlugin() = default;

  ~SimSpawnerPlugin() override
  {
    update_begin_conn_.reset();
    update_end_conn_.reset();
    if (ros_node_) {
      drone_sim::Ros2Runtime::Instance().RemoveNode(ros_node_);
    }
  }

  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;

    if (sdf->HasElement("defender_name")) {
      legacy_defender_name_ = sdf->Get<std::string>("defender_name");
    }
    if (sdf->HasElement("defender_prefix")) {
      defender_prefix_ = sdf->Get<std::string>("defender_prefix");
    }

    try {
      models_dir_ = ament_index_cpp::get_package_share_directory("drone_intercept_sim") + "/models";
    } catch (...) {
      if (const char * env_dir = std::getenv("DRONE_INTERCEPT_MODELS_DIR")) {
        models_dir_ = env_dir;
      }
    }

    if (world_->Physics() && world_->Physics()->GetContactManager()) {
      world_->Physics()->GetContactManager()->SetNeverDropContacts(true);
    }

    drone_sim::Ros2Runtime::Instance();
    ros_node_ = std::make_shared<rclcpp::Node>("sim_spawner_gz_plugin");

    // Telemetry & Event Publishers
    intruder_odom_pub_ = ros_node_->create_publisher<nav_msgs::msg::Odometry>("/intruder/odom", 10);
    intruders_state_pub_ = ros_node_->create_publisher<std_msgs::msg::String>("/fleet/intruders_state", 20);
    fleet_odom_pub_ = ros_node_->create_publisher<std_msgs::msg::String>("/fleet/defenders_odom", 20);
    collision_pub_ = ros_node_->create_publisher<std_msgs::msg::String>("/sim/collision", 30);
    ground_impact_pub_ = ros_node_->create_publisher<std_msgs::msg::String>("/sim/ground_impact", 30);
    friendly_collision_pub_ = ros_node_->create_publisher<std_msgs::msg::String>("/sim/friendly_collision", 20);

    // Subscriptions
    spawn_intruder_sub_ = ros_node_->create_subscription<std_msgs::msg::String>(
      "/sim/spawn_intruder", 50,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        IntruderSpawnReq req;
        req.requested_name = ExtractJsonString(msg->data, "name", "");
        req.model_type = ExtractJsonString(msg->data, "model_type", "mortar");
        req.x = ExtractJsonDouble(msg->data, "x", 15.0);
        req.y = ExtractJsonDouble(msg->data, "y", 0.0);
        req.z = ExtractJsonDouble(msg->data, "z", 1.0);
        req.vx = ExtractJsonDouble(msg->data, "vx", -5.0);
        req.vy = ExtractJsonDouble(msg->data, "vy", 0.0);
        req.vz = ExtractJsonDouble(msg->data, "vz", 10.0);
        req.use_gravity = ExtractJsonBool(msg->data, "gravity", false);
        req.multi = ExtractJsonBool(msg->data, "multi", false);
        std::lock_guard<std::mutex> lock(mutex_);
        pending_intruder_spawns_.push(req);
      });

    spawn_defender_sub_ = ros_node_->create_subscription<std_msgs::msg::String>(
      "/sim/spawn_defender", 50,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        DefenderSpawnReq req;
        req.name = ExtractJsonString(msg->data, "name", "defender_1");
        req.x = ExtractJsonDouble(msg->data, "x", 0.0);
        req.y = ExtractJsonDouble(msg->data, "y", 0.0);
        req.z = ExtractJsonDouble(msg->data, "z", 5.0);
        req.yaw = ExtractJsonDouble(msg->data, "yaw", 0.0);
        req.detection_radius = ExtractJsonDouble(msg->data, "detection_radius", 5.0);
        req.show_zone = ExtractJsonBool(msg->data, "show_zone", true);
        req.zone_transparency = ExtractJsonDouble(msg->data, "zone_transparency", 0.91);
        req.max_speed = ExtractJsonDouble(msg->data, "max_speed", 22.0);
        std::lock_guard<std::mutex> lock(mutex_);
        pending_defender_spawns_.push(req);
      });

    clear_sub_ = ros_node_->create_subscription<std_msgs::msg::Empty>(
      "/sim/clear_intruders", 10,
      [this](const std_msgs::msg::Empty::SharedPtr) {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_clear_all_ = true;
      });

    clear_by_name_sub_ = ros_node_->create_subscription<std_msgs::msg::String>(
      "/sim/clear_intruder_by_name", 50,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (!msg->data.empty()) {
          std::lock_guard<std::mutex> lock(mutex_);
          pending_clear_names_.push(msg->data);
        }
      });

    stop_intruder_sub_ = ros_node_->create_subscription<std_msgs::msg::Empty>(
      "/sim/stop_intruder", 10,
      [this](const std_msgs::msg::Empty::SharedPtr) {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_stop_legacy_ = true;
      });

    intruder_cmd_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      "/intruder/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_legacy_cmd_vel_.Set(msg->linear.x, msg->linear.y, msg->linear.z);
        has_pending_legacy_cmd_vel_ = true;
      });

    drone_sim::Ros2Runtime::Instance().AddNode(ros_node_);

    last_intruder_pub_time_ = world_->SimTime();
    last_fleet_odom_time_ = world_->SimTime();
    last_friendly_col_time_ = common::Time(0, 0);

    update_begin_conn_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&SimSpawnerPlugin::OnUpdateBegin, this));
    update_end_conn_ = event::Events::ConnectWorldUpdateEnd(
      std::bind(&SimSpawnerPlugin::OnUpdateEnd, this));

    RCLCPP_INFO(
      ros_node_->get_logger(),
      "SimSpawnerPlugin (Ballistic + Multi-Swarm) loaded (models_dir: %s)",
      models_dir_.c_str());
  }

private:
  struct IntruderSpawnReq
  {
    std::string requested_name;
    std::string model_type{"mortar"};
    double x{15.0}, y{0.0}, z{1.0};
    double vx{-5.0}, vy{0.0}, vz{10.0};
    bool use_gravity{false};
    bool multi{false};
  };

  struct ActiveIntruder
  {
    std::string name;
    physics::ModelPtr model;
    ignition::math::Vector3d initial_vel{0.0, 0.0, 0.0};
    bool use_gravity{false};
    bool initial_vel_applied{false};
    bool stopped{false};
    bool resolved{false};
    common::Time spawn_sim_time;
    double max_z_seen{0.0};
  };

  struct DefenderSpawnReq
  {
    std::string name{"defender_1"};
    double x{0.0}, y{0.0}, z{5.0}, yaw{0.0};
    double detection_radius{5.0};
    bool show_zone{true};
    double zone_transparency{0.91};
    double max_speed{22.0};
  };

  struct ManagedDefender
  {
    std::string name;
    physics::ModelPtr model;
    double max_speed{22.0};
    ignition::math::Vector3d cmd_lin{0.0, 0.0, 0.0};
    double cmd_yaw_rate{0.0};
    common::Time last_cmd_time;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub;
  };

  bool IsDefenderName(const std::string & name) const
  {
    return StartsWith(name, defender_prefix_) || name == legacy_defender_name_;
  }

  static bool IsGroundName(const std::string & name)
  {
    return name == "dome_ground" || name == "arena_ground" || name == "ground_plane";
  }

  std::string LoadAndPatchDefenderSdf(const DefenderSpawnReq & req)
  {
    const std::string path = models_dir_ + "/defender_drone/model.sdf";
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
      RCLCPP_ERROR(ros_node_->get_logger(), "Failed to open defender SDF: %s", path.c_str());
      return "";
    }
    std::stringstream buffer;
    buffer << ifs.rdbuf();
    std::string sdf_xml = buffer.str();

    sdf_xml = std::regex_replace(
      sdf_xml, std::regex("<model\\s+name=['\"][^'\"]*['\"]\\s*>"),
      "<model name='" + req.name + "'>");

    std::ostringstream pose_tag;
    pose_tag << "<pose>" << req.x << " " << req.y << " " << req.z << " 0 0 " << req.yaw << "</pose>";
    sdf_xml = std::regex_replace(
      sdf_xml, std::regex("<model name='" + req.name + "'>"),
      "<model name='" + req.name + "'>\n    " + pose_tag.str());

    sdf_xml = StripXmlBlock(sdf_xml, "<plugin name=\"defender_velocity_controller\"", "</plugin>");

    if (!req.show_zone) {
      sdf_xml = StripXmlBlock(sdf_xml, "<visual name=\"detection_zone_sphere\">", "</visual>");
    } else {
      const auto zpos = sdf_xml.find("<visual name=\"detection_zone_sphere\">");
      const auto zend = (zpos != std::string::npos) ? sdf_xml.find("</visual>", zpos) : std::string::npos;
      if (zpos != std::string::npos && zend != std::string::npos) {
        std::string zone_block = sdf_xml.substr(zpos, zend - zpos + 9);
        std::ostringstream rad_ss, trans_ss, alpha_ss;
        rad_ss << "<radius>" << req.detection_radius << "</radius>";
        trans_ss << "<transparency>" << req.zone_transparency << "</transparency>";
        const double alpha = std::clamp(1.0 - req.zone_transparency, 0.04, 0.35);
        alpha_ss << alpha;
        zone_block = std::regex_replace(zone_block, std::regex("<radius>[^<]*</radius>"), rad_ss.str());
        zone_block = std::regex_replace(zone_block, std::regex("<transparency>[^<]*</transparency>"), trans_ss.str());
        zone_block = std::regex_replace(
          zone_block,
          std::regex("<diffuse>0\\.0 0\\.75 1\\.0 [^<]*</diffuse>"),
          "<diffuse>0.0 0.75 1.0 " + alpha_ss.str() + "</diffuse>");
        sdf_xml = sdf_xml.substr(0, zpos) + zone_block + sdf_xml.substr(zend + 9);
      }
    }
    return sdf_xml;
  }

  std::string LoadAndPatchIntruderSdf(const IntruderSpawnReq & req, const std::string & unique_name)
  {
    std::string folder = "intruder_mortar";
    if (req.model_type == "drone") {
      folder = "intruder_drone";
    } else if (req.model_type == "sphere" || req.model_type == "projectile") {
      folder = "intruder_projectile";
    } else if (req.model_type == "box") {
      folder = "intruder_box";
    } else if (req.model_type == "mortar" || req.model_type == "ballistic") {
      folder = "intruder_mortar";
    }

    const std::string path = models_dir_ + "/" + folder + "/model.sdf";
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
      RCLCPP_ERROR(ros_node_->get_logger(), "Failed to open intruder SDF: %s", path.c_str());
      return "";
    }
    std::stringstream buffer;
    buffer << ifs.rdbuf();
    std::string sdf_xml = buffer.str();

    sdf_xml = std::regex_replace(
      sdf_xml, std::regex("<model\\s+name=['\"][^'\"]*['\"]\\s*>"),
      "<model name='" + unique_name + "'>");

    double yaw = 0.0;
    if (std::hypot(req.vx, req.vy) > 1e-3) {
      yaw = std::atan2(req.vy, req.vx);
    }

    std::ostringstream pose_tag;
    pose_tag << "<pose>" << req.x << " " << req.y << " " << req.z << " 0 0 " << yaw << "</pose>";

    if (sdf_xml.find("<!--SPAWN_POSE-->") != std::string::npos) {
      sdf_xml = std::regex_replace(sdf_xml, std::regex("<!--SPAWN_POSE-->"), pose_tag.str());
    } else {
      sdf_xml = std::regex_replace(
        sdf_xml, std::regex("<model name='" + unique_name + "'>"),
        "<model name='" + unique_name + "'>\n    " + pose_tag.str());
    }
    return sdf_xml;
  }

  void RegisterManagedDefender(const DefenderSpawnReq & req)
  {
    const std::string name = req.name;
    auto entry = std::make_shared<ManagedDefender>();
    entry->name = name;
    entry->max_speed = req.max_speed;
    entry->last_cmd_time = world_->SimTime();

    const std::string odom_topic = "/" + name + "/odom";
    const std::string cmd_topic = "/" + name + "/cmd_vel";

    entry->odom_pub = ros_node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic, 10);
    entry->cmd_sub = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      cmd_topic, 10,
      [this, name](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(defender_cmd_mutex_);
        auto it = defenders_.find(name);
        if (it != defenders_.end()) {
          it->second->cmd_lin.Set(msg->linear.x, msg->linear.y, msg->linear.z);
          it->second->cmd_yaw_rate = msg->angular.z;
          it->second->last_cmd_time = world_->SimTime();
        }
      });

    {
      std::lock_guard<std::mutex> lock(defender_cmd_mutex_);
      defenders_[name] = entry;
    }

    const std::string sdf_xml = LoadAndPatchDefenderSdf(req);
    if (!sdf_xml.empty()) {
      world_->InsertModelString(sdf_xml);
    }
  }

  void DespawnIntruderNow(const std::string & name)
  {
    world_->RemoveModel(name);
    intruders_.erase(name);
  }

  void OnUpdateBegin()
  {
    std::vector<DefenderSpawnReq> def_spawns;
    std::vector<IntruderSpawnReq> intr_spawns;
    std::vector<std::string> clear_names;
    bool clear_all = false;
    bool stop_legacy = false;
    bool apply_legacy_vel = false;
    ignition::math::Vector3d legacy_vel;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      while (!pending_defender_spawns_.empty()) {
        def_spawns.push_back(pending_defender_spawns_.front());
        pending_defender_spawns_.pop();
      }
      while (!pending_intruder_spawns_.empty()) {
        intr_spawns.push_back(pending_intruder_spawns_.front());
        pending_intruder_spawns_.pop();
      }
      while (!pending_clear_names_.empty()) {
        clear_names.push_back(pending_clear_names_.front());
        pending_clear_names_.pop();
      }
      if (pending_clear_all_) {
        clear_all = true;
        pending_clear_all_ = false;
      }
      if (pending_stop_legacy_) {
        stop_legacy = true;
        pending_stop_legacy_ = false;
      }
      if (has_pending_legacy_cmd_vel_) {
        apply_legacy_vel = true;
        legacy_vel = pending_legacy_cmd_vel_;
        has_pending_legacy_cmd_vel_ = false;
      }
    }

    const common::Time now = world_->SimTime();

    // 1. Spawn any requested defender drones
    for (const auto & dreq : def_spawns) {
      if (world_->ModelByName(dreq.name)) {
        world_->RemoveModel(dreq.name);
      }
      RegisterManagedDefender(dreq);
    }

    // 2. Drive all managed defender drones (gravity-free 3D velocity control)
    {
      std::lock_guard<std::mutex> lock(defender_cmd_mutex_);
      for (auto & kv : defenders_) {
        auto & d = kv.second;
        if (!d->model) {
          d->model = world_->ModelByName(d->name);
        }
        if (!d->model) {
          continue;
        }
        for (auto & link : d->model->GetLinks()) {
          link->SetGravityMode(false);
        }

        ignition::math::Vector3d lin_vel(0.0, 0.0, 0.0);
        double yaw_rate = 0.0;
        if ((now - d->last_cmd_time).Double() <= 1.0) {
          lin_vel = d->cmd_lin;
          yaw_rate = d->cmd_yaw_rate;
        }

        const double speed = lin_vel.Length();
        if (speed > d->max_speed && speed > 1e-6) {
          lin_vel *= (d->max_speed / speed);
        }

        const auto pose = d->model->WorldPose();
        double target_yaw_rate = yaw_rate;
        const double horiz_speed = std::hypot(lin_vel.X(), lin_vel.Y());
        if (std::abs(yaw_rate) < 1e-4 && horiz_speed > 0.3) {
          double desired_yaw = std::atan2(lin_vel.Y(), lin_vel.X());
          double yaw_err = desired_yaw - pose.Rot().Yaw();
          while (yaw_err > M_PI) { yaw_err -= 2.0 * M_PI; }
          while (yaw_err < -M_PI) { yaw_err += 2.0 * M_PI; }
          target_yaw_rate = std::clamp(4.0 * yaw_err, -4.0, 4.0);
        }

        d->model->SetLinearVel(lin_vel);
        d->model->SetAngularVel(
          ignition::math::Vector3d(
            -8.0 * pose.Rot().Roll(),
            -8.0 * pose.Rot().Pitch(),
            target_yaw_rate));
      }
    }

    if (!defenders_.empty() && (now - last_fleet_odom_time_).Double() >= 0.025) {
      last_fleet_odom_time_ = now;
      PublishFleetOdometry();
    }

    // 3. Process intruder clears (instant despawn for VMware performance!)
    if (clear_all) {
      std::vector<std::string> all_names;
      for (const auto & kv : intruders_) {
        all_names.push_back(kv.first);
      }
      for (const auto & n : all_names) {
        DespawnIntruderNow(n);
      }
    }

    for (const auto & cname : clear_names) {
      if (intruders_.count(cname) > 0) {
        DespawnIntruderNow(cname);
      } else if (world_->ModelByName(cname)) {
        world_->RemoveModel(cname);
      }
    }

    // 4. Spawn newly requested intruders (supports concurrent multi-projectile salvos!)
    for (const auto & ireq : intr_spawns) {
      if (!ireq.multi) {
        // Legacy single-intruder replace behavior
        std::vector<std::string> old_names;
        for (const auto & kv : intruders_) {
          old_names.push_back(kv.first);
        }
        for (const auto & n : old_names) {
          DespawnIntruderNow(n);
        }
      }

      ++spawn_counter_;
      const std::string uname =
        (!ireq.requested_name.empty() && StartsWith(ireq.requested_name, "intruder_"))
        ? ireq.requested_name
        : ("intruder_" + std::to_string(spawn_counter_));

      if (intruders_.count(uname) > 0) {
        DespawnIntruderNow(uname);
      }

      ActiveIntruder entry;
      entry.name = uname;
      entry.initial_vel.Set(ireq.vx, ireq.vy, ireq.vz);
      entry.use_gravity = ireq.use_gravity;
      entry.spawn_sim_time = now;
      entry.max_z_seen = ireq.z;
      intruders_[uname] = entry;

      const std::string sdf_xml = LoadAndPatchIntruderSdf(ireq, uname);
      if (!sdf_xml.empty()) {
        world_->InsertModelString(sdf_xml);
        RCLCPP_INFO(
          ros_node_->get_logger(),
          "Spawned '%s' (%s) pos=(%.2f, %.2f, %.2f) vel=(%.2f, %.2f, %.2f) gravity=%s multi=%s",
          uname.c_str(), ireq.model_type.c_str(),
          ireq.x, ireq.y, ireq.z, ireq.vx, ireq.vy, ireq.vz,
          ireq.use_gravity ? "true" : "false", ireq.multi ? "true" : "false");
      }
    }

    // 5. Legacy single-intruder stop / cmd_vel override
    if (stop_legacy && intruders_.size() == 1) {
      auto & only = intruders_.begin()->second;
      only.stopped = true;
      only.initial_vel.Set(0.0, 0.0, 0.0);
    }
    if (apply_legacy_vel && intruders_.size() == 1) {
      auto & only = intruders_.begin()->second;
      only.use_gravity = false;
      only.stopped = false;
      only.initial_vel = legacy_vel;
    }

    // 6. Drive all active intruders (ballistic gravity OR constant-velocity flight)
    std::vector<std::string> oob_despawn;
    for (auto & kv : intruders_) {
      auto & intr = kv.second;
      if (!intr.model) {
        intr.model = world_->ModelByName(intr.name);
      }
      if (!intr.model) {
        continue;
      }

      const auto pose = intr.model->WorldPose();
      if (pose.Pos().Z() > intr.max_z_seen) {
        intr.max_z_seen = pose.Pos().Z();
      }

      if (intr.stopped) {
        for (auto & link : intr.model->GetLinks()) {
          link->SetGravityMode(false);
        }
        intr.model->SetLinearVel(ignition::math::Vector3d::Zero);
        intr.model->SetAngularVel(ignition::math::Vector3d::Zero);
      } else if (intr.use_gravity) {
        for (auto & link : intr.model->GetLinks()) {
          link->SetGravityMode(true);
        }
        if (!intr.initial_vel_applied) {
          intr.model->SetLinearVel(intr.initial_vel);
          intr.model->SetAngularVel(ignition::math::Vector3d::Zero);
          intr.initial_vel_applied = true;
        }
      } else {
        for (auto & link : intr.model->GetLinks()) {
          link->SetGravityMode(false);
        }
        intr.model->SetLinearVel(intr.initial_vel);
        intr.model->SetAngularVel(
          ignition::math::Vector3d(-6.0 * pose.Rot().Roll(), -6.0 * pose.Rot().Pitch(), 0.0));
      }

      // Out-of-bounds cleanup guard
      if (std::hypot(pose.Pos().X(), pose.Pos().Y()) > 65.0 || pose.Pos().Z() < -2.0) {
        oob_despawn.push_back(intr.name);
      }
    }

    for (const auto & n : oob_despawn) {
      DespawnIntruderNow(n);
    }

    // 7. Publish multi-intruder state map at 40 Hz (even when empty so nodes know threats cleared!)
    if ((now - last_intruder_pub_time_).Double() >= 0.025) {
      last_intruder_pub_time_ = now;
      PublishIntrudersState();
    }
  }

  void OnUpdateEnd()
  {
    auto physics = world_->Physics();
    if (!physics) { return; }
    auto contact_mgr = physics->GetContactManager();
    if (!contact_mgr) { return; }

    const unsigned int count = contact_mgr->GetContactCount();
    const auto & contacts = contact_mgr->GetContacts();
    const common::Time now = world_->SimTime();

    std::vector<std::string> to_despawn;

    // 1. Inspect ODE physics contacts (Friendly collision, Intercept collision, Ground impact)
    for (unsigned int i = 0; i < count && i < contacts.size(); ++i) {
      const auto * c = contacts[i];
      if (!c || !c->collision1 || !c->collision2) { continue; }
      auto m1 = c->collision1->GetModel();
      auto m2 = c->collision2->GetModel();
      if (!m1 || !m2) { continue; }

      const std::string n1 = m1->GetName();
      const std::string n2 = m2->GetName();
      if (n1 == n2) { continue; }

      // (a) Friendly-vs-Friendly collision guard
      if (IsDefenderName(n1) && IsDefenderName(n2)) {
        if ((now - last_friendly_col_time_).Double() >= 0.5) {
          last_friendly_col_time_ = now;
          const double dist = m1->WorldPose().Pos().Distance(m2->WorldPose().Pos());
          std::ostringstream oss;
          oss << "{\"defender_a\":\"" << n1 << "\",\"defender_b\":\"" << n2
              << "\",\"distance\":" << dist << "}";
          std_msgs::msg::String msg;
          msg.data = oss.str();
          friendly_collision_pub_->publish(msg);
          RCLCPP_ERROR(
            ros_node_->get_logger(),
            "[FRIENDLY COLLISION!] %s collided with %s (dist=%.3fm)",
            n1.c_str(), n2.c_str(), dist);
        }
        continue;
      }

      // (b) Defender-vs-Intruder physical interception
      std::string hit_def, hit_intr;
      if (IsDefenderName(n1) && intruders_.count(n2) > 0) {
        hit_def = n1;
        hit_intr = n2;
      } else if (IsDefenderName(n2) && intruders_.count(n1) > 0) {
        hit_def = n2;
        hit_intr = n1;
      }

      if (!hit_def.empty()) {
        auto & intr = intruders_[hit_intr];
        if (!intr.resolved) {
          intr.resolved = true;
          auto def_model = world_->ModelByName(hit_def);
          const auto p_int = intr.model ? intr.model->WorldPose().Pos() : ignition::math::Vector3d::Zero;
          const double dist = def_model ? def_model->WorldPose().Pos().Distance(p_int) : 0.0;

          std::ostringstream oss;
          oss << "{\"defender\":\"" << hit_def
              << "\",\"intruder\":\"" << hit_intr
              << "\",\"distance\":" << dist
              << ",\"x\":" << p_int.X()
              << ",\"y\":" << p_int.Y()
              << ",\"z\":" << p_int.Z() << "}";
          std_msgs::msg::String msg;
          msg.data = oss.str();
          collision_pub_->publish(msg);

          // Immediate despawn for VMware performance
          to_despawn.push_back(hit_intr);
        }
        continue;
      }

      // (c) Intruder-vs-Ground impact contact
      std::string g_intr;
      if (IsGroundName(n1) && intruders_.count(n2) > 0) {
        g_intr = n2;
      } else if (IsGroundName(n2) && intruders_.count(n1) > 0) {
        g_intr = n1;
      }
      if (!g_intr.empty()) {
        auto & intr = intruders_[g_intr];
        if (!intr.resolved && (now - intr.spawn_sim_time).Double() > 0.35) {
          ReportGroundImpact(intr);
          to_despawn.push_back(g_intr);
        }
      }
    }

    // 2. Altitude-threshold ground impact check (z <= 0.25m while descending)
    for (auto & kv : intruders_) {
      auto & intr = kv.second;
      if (intr.resolved || !intr.model) { continue; }
      const double flight_time = (now - intr.spawn_sim_time).Double();
      if (flight_time < 0.35) { continue; }

      const auto pos = intr.model->WorldPose().Pos();
      const auto vel = intr.model->WorldLinearVel();
      if (pos.Z() <= 0.25 && vel.Z() <= 0.0) {
        ReportGroundImpact(intr);
        to_despawn.push_back(intr.name);
      }
    }

    // 3. Immediately despawn all resolved projectiles to keep VMware FPS high
    std::set<std::string> unique_despawn(to_despawn.begin(), to_despawn.end());
    for (const auto & n : unique_despawn) {
      DespawnIntruderNow(n);
    }
  }

  void ReportGroundImpact(ActiveIntruder & intr)
  {
    intr.resolved = true;
    const auto pos = intr.model ? intr.model->WorldPose().Pos() : ignition::math::Vector3d::Zero;
    const double r_xy = std::hypot(pos.X(), pos.Y());
    const bool in_zone = (r_xy <= 4.5);

    std::ostringstream oss;
    oss << "{\"intruder\":\"" << intr.name
        << "\",\"x\":" << pos.X()
        << ",\"y\":" << pos.Y()
        << ",\"z\":" << pos.Z()
        << ",\"dist_from_center\":" << r_xy
        << ",\"in_protected_zone\":" << (in_zone ? "true" : "false") << "}";

    std_msgs::msg::String msg;
    msg.data = oss.str();
    ground_impact_pub_->publish(msg);

    RCLCPP_WARN(
      ros_node_->get_logger(),
      "[GROUND IMPACT / DEFENSE FAILED!] '%s' hit ground at (%.2f, %.2f, %.2f) r=%.2fm -> Despawning.",
      intr.name.c_str(), pos.X(), pos.Y(), pos.Z(), r_xy);
  }

  void PublishFleetOdometry()
  {
    std::ostringstream fleet_json;
    fleet_json << "{";
    bool first = true;
    const auto stamp = ros_node_->now();

    std::lock_guard<std::mutex> lock(defender_cmd_mutex_);
    for (auto & kv : defenders_) {
      auto & d = kv.second;
      if (!d->model) { continue; }
      const auto pose = d->model->WorldPose();
      const auto lin_vel = d->model->WorldLinearVel();
      const auto ang_vel = d->model->WorldAngularVel();

      nav_msgs::msg::Odometry odom;
      odom.header.stamp = stamp;
      odom.header.frame_id = "world";
      odom.child_frame_id = d->name;

      odom.pose.pose.position.x = pose.Pos().X();
      odom.pose.pose.position.y = pose.Pos().Y();
      odom.pose.pose.position.z = pose.Pos().Z();
      odom.pose.pose.orientation.x = pose.Rot().X();
      odom.pose.pose.orientation.y = pose.Rot().Y();
      odom.pose.pose.orientation.z = pose.Rot().Z();
      odom.pose.pose.orientation.w = pose.Rot().W();

      odom.twist.twist.linear.x = lin_vel.X();
      odom.twist.twist.linear.y = lin_vel.Y();
      odom.twist.twist.linear.z = lin_vel.Z();
      odom.twist.twist.angular.x = ang_vel.X();
      odom.twist.twist.angular.y = ang_vel.Y();
      odom.twist.twist.angular.z = ang_vel.Z();

      d->odom_pub->publish(odom);

      if (!first) { fleet_json << ","; }
      first = false;
      fleet_json << "\"" << d->name << "\":["
                 << pose.Pos().X() << "," << pose.Pos().Y() << "," << pose.Pos().Z() << "]";
    }
    fleet_json << "}";

    std_msgs::msg::String fmsg;
    fmsg.data = fleet_json.str();
    fleet_odom_pub_->publish(fmsg);
  }

  void PublishIntrudersState()
  {
    std::ostringstream json;
    json << "{";
    bool first = true;
    const auto stamp = ros_node_->now();

    for (auto & kv : intruders_) {
      auto & intr = kv.second;
      if (intr.resolved || !intr.model) { continue; }
      const auto pose = intr.model->WorldPose();
      const auto vel = intr.model->WorldLinearVel();

      if (!first) { json << ","; }
      first = false;
      json << "\"" << intr.name << "\":{"
           << "\"pos\":[" << pose.Pos().X() << "," << pose.Pos().Y() << "," << pose.Pos().Z() << "],"
           << "\"vel\":[" << vel.X() << "," << vel.Y() << "," << vel.Z() << "],"
           << "\"gravity\":" << (intr.use_gravity ? "true" : "false")
           << "}";

      // Backward compatibility: also publish /intruder/odom when only 1 intruder is active
      if (intruders_.size() == 1) {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = "world";
        odom.child_frame_id = intr.name;
        odom.pose.pose.position.x = pose.Pos().X();
        odom.pose.pose.position.y = pose.Pos().Y();
        odom.pose.pose.position.z = pose.Pos().Z();
        odom.pose.pose.orientation.w = 1.0;
        odom.twist.twist.linear.x = vel.X();
        odom.twist.twist.linear.y = vel.Y();
        odom.twist.twist.linear.z = vel.Z();
        intruder_odom_pub_->publish(odom);
      }
    }
    json << "}";

    std_msgs::msg::String msg;
    msg.data = json.str();
    intruders_state_pub_->publish(msg);
  }

  physics::WorldPtr world_;
  event::ConnectionPtr update_begin_conn_;
  event::ConnectionPtr update_end_conn_;

  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr intruder_odom_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr intruders_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fleet_odom_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr collision_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ground_impact_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr friendly_collision_pub_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr spawn_intruder_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr spawn_defender_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr clear_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr clear_by_name_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_intruder_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr intruder_cmd_sub_;

  std::string legacy_defender_name_{"defender_drone"};
  std::string defender_prefix_{"defender_"};
  std::string models_dir_;

  std::mutex mutex_;
  std::queue<DefenderSpawnReq> pending_defender_spawns_;
  std::queue<IntruderSpawnReq> pending_intruder_spawns_;
  std::queue<std::string> pending_clear_names_;
  bool pending_clear_all_{false};
  bool pending_stop_legacy_{false};
  bool has_pending_legacy_cmd_vel_{false};
  ignition::math::Vector3d pending_legacy_cmd_vel_{0.0, 0.0, 0.0};

  std::mutex defender_cmd_mutex_;
  std::map<std::string, std::shared_ptr<ManagedDefender>> defenders_;

  int spawn_counter_{0};
  std::map<std::string, ActiveIntruder> intruders_;

  common::Time last_intruder_pub_time_;
  common::Time last_fleet_odom_time_;
  common::Time last_friendly_col_time_;
};

GZ_REGISTER_WORLD_PLUGIN(SimSpawnerPlugin)

}  // namespace gazebo
