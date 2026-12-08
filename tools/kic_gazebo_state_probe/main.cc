// Offline test harness. The only inputs are a local world and synthetic states.
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string_view>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>

namespace {

constexpr std::array kJoints = {"joint1", "joint2", "joint3", "joint4",
                                "joint5", "joint6", "gripper",
                                "gripper_joint1", "gripper_joint2"};
constexpr std::array kLinks = {"base_link", "link1", "link2", "link3", "link4",
                              "link5", "link6", "gripper_link1", "gripper_link2"};
constexpr std::size_t kGripper = 6;
constexpr std::size_t kNativeSteps = 500;
using Configuration = std::array<double, kJoints.size()>;

class StateProbe final : public gz::sim::System,
                         public gz::sim::ISystemPreUpdate,
                         public gz::sim::ISystemPostUpdate {
 public:
  StateProbe(std::vector<Configuration> configurations, std::ostream& output,
             bool nativeMimic)
      : configurations_(std::move(configurations)), output_(output),
        nativeMimic_(nativeMimic) {}

  void PreUpdate(const gz::sim::UpdateInfo& info,
                 gz::sim::EntityComponentManager& ecm) override {
    if (info.paused || failed_ || completed_ == configurations_.size()) {
      return;
    }
    if (!initialized_) {
      initialized_ = Initialize(ecm);
      failed_ = !initialized_;
      return;
    }
    const auto resetCount = nativeMimic_ ? kGripper : kJoints.size();
    for (std::size_t i = 0; i < resetCount; ++i) {
      gz::sim::Joint joint(joints_[i]);
      joint.ResetPosition(ecm, {configurations_[completed_][i]});
      joint.ResetVelocity(ecm, {0.0});
    }
    if (nativeMimic_) {
      gz::sim::Joint gripper(joints_[kGripper]);
      const auto position = gripper.Position(ecm);
      if (!position || position->size() != 1 || !std::isfinite(position->front())) {
        std::cerr << "No finite leader position for simulated gripper drive\n";
        failed_ = true;
        return;
      }
      const double error = configurations_[completed_][kGripper] - position->front();
      gripper.SetVelocity(ecm, {std::clamp(50.0 * error, -0.5, 0.5)});
    }
    pending_ = true;
  }

  void PostUpdate(const gz::sim::UpdateInfo& info,
                  const gz::sim::EntityComponentManager& ecm) override {
    if (info.paused || failed_ || !pending_) {
      return;
    }
    pending_ = false;
    if (nativeMimic_ && ++stepsInCase_ < kNativeSteps) {
      return;
    }
    stepsInCase_ = 0;
    for (std::size_t i = 0; i < kJoints.size(); ++i) {
      const auto measured = gz::sim::Joint(joints_[i]).Position(ecm);
      if (!measured || measured->size() != 1 || !std::isfinite(measured->front())) {
        std::cerr << "No finite physics position for " << kJoints[i] << '\n';
        failed_ = true;
        return;
      }
      output_ << completed_ << " joint " << kJoints[i] << ' ' << measured->front() << '\n';
    }
    for (std::size_t i = 0; i < kLinks.size(); ++i) {
      const auto pose = gz::sim::worldPose(links_[i], ecm);
      output_ << completed_ << " link " << kLinks[i]
              << ' ' << pose.Pos().X() << ' ' << pose.Pos().Y() << ' ' << pose.Pos().Z()
              << ' ' << pose.Rot().X() << ' ' << pose.Rot().Y() << ' ' << pose.Rot().Z()
              << ' ' << pose.Rot().W() << '\n';
    }
    ++completed_;
  }

  bool Complete() const {
    return !failed_ && completed_ == configurations_.size() && output_.good();
  }

 private:
  bool Initialize(gz::sim::EntityComponentManager& ecm) {
    const auto entity = ecm.EntityByComponents(
        gz::sim::components::Model(), gz::sim::components::Name("piper_x"));
    const gz::sim::Model model(entity);
    for (std::size_t i = 0; i < kJoints.size(); ++i) {
      joints_[i] = model.JointByName(ecm, kJoints[i]);
      if (joints_[i] == gz::sim::kNullEntity) {
        std::cerr << "Missing simulated joint " << kJoints[i] << '\n';
        return false;
      }
      gz::sim::Joint(joints_[i]).EnablePositionCheck(ecm);
    }
    for (std::size_t i = 0; i < kLinks.size(); ++i) {
      links_[i] = model.LinkByName(ecm, kLinks[i]);
      if (links_[i] == gz::sim::kNullEntity) {
        std::cerr << "Missing simulated link " << kLinks[i] << '\n';
        return false;
      }
    }
    return true;
  }

  std::vector<Configuration> configurations_;
  std::ostream& output_;
  std::array<gz::sim::Entity, kJoints.size()> joints_{};
  std::array<gz::sim::Entity, kLinks.size()> links_{};
  std::size_t completed_ = 0;
  std::size_t stepsInCase_ = 0;
  bool nativeMimic_;
  bool initialized_ = false;
  bool pending_ = false;
  bool failed_ = false;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::string_view(argv[1]) == "--version") {
    std::cout << KIC_GZ_SIM_VERSION << '\n';
    return 0;
  }
  const bool nativeMimic = argc == 5 && std::string_view(argv[4]) == "--native-mimic";
  if (argc != 4 && !nativeMimic) {
    std::cerr << "Usage: kic_gazebo_state_probe WORLD STATES OUTPUT [--native-mimic]\n";
    return 2;
  }
  std::ifstream input(argv[2]);
  if (!input) {
    std::cerr << "Cannot open state input\n";
    return 2;
  }
  std::vector<Configuration> configurations;
  for (Configuration q; input >> std::ws && !input.eof();) {
    for (double& position : q) {
      if (!(input >> position) || !std::isfinite(position)) {
        std::cerr << "Expected nine finite coordinates per configuration\n";
        return 2;
      }
    }
    configurations.push_back(q);
  }
  if (configurations.empty()) {
    std::cerr << "Expected at least one configuration\n";
    return 2;
  }
  std::ofstream output(argv[3]);
  if (!output) {
    std::cerr << "Cannot open probe output\n";
    return 2;
  }
  output << std::setprecision(17);
  gz::sim::ServerConfig config;
  if (!config.SetSdfFile(argv[1])) {
    return 2;
  }
  if (nativeMimic) {
    gz::common::Console::SetVerbosity(3);
  }
  gz::sim::Server server(config);
  const auto stepCount = configurations.size() * (nativeMimic ? kNativeSteps : 1) + 1;
  auto probe = std::make_shared<StateProbe>(std::move(configurations), output, nativeMimic);
  if (!server.AddSystem(probe).value_or(false) ||
      !server.Run(true, stepCount, false) || !probe->Complete()) {
    std::cerr << "The runtime did not return every requested state\n";
    return 1;
  }
  output.flush();
  return output.good() ? 0 : 2;
}
