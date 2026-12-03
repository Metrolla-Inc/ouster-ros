// Recording playback for the Metrolla driver contract (docs/METROLLA_DRIVER_CONTRACT.md).
//
// The vendor's os_pcap component only replays a pcap file's packets (topics lidar_packets and
// imu_packets); its os_cloud component turns them into PointCloud2, IMU and telemetry. The vendor
// composes the two with a launch file (launch/replay_pcap.launch.xml). This executable loads both
// components into one process instead, the way rclcpp_components' generated single-node
// executables load one (rclcpp_components/node_main.cpp.in), so the contract can exec it as PID 1
// like the live os_driver, and SIGTERM reaches the nodes directly.
//
// ROS arguments (--ros-args: the namespace, the rendered parameter file, the points remap) are
// global and apply to both nodes; each keeps its own name (os_cloud, os_pcap). os_cloud is created
// first so it is subscribed to the latched metadata before os_pcap publishes it.
//
// Exit: 0 when the executor stops (SIGTERM or SIGINT, or os_pcap reached the end of the file with
// loop off: it calls rclcpp::shutdown()); 1 when a component cannot be loaded.

#include <exception>
#include <memory>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_prefix.hpp>
#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>

namespace {

struct Component {
    const char* library;
    const char* factory;  // the class name rclcpp_components_register_node registers
};

const Component COMPONENTS[] = {
    {"libos_cloud_component.so",
     "rclcpp_components::NodeFactoryTemplate<ouster_ros::OusterCloud>"},
    {"libos_pcap_component.so",
     "rclcpp_components::NodeFactoryTemplate<ouster_ros::OusterPcap>"},
};

}  // namespace

int main(int argc, char* argv[]) {
    auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
    auto logger = rclcpp::get_logger("os_pcap_driver");
    if (args.size() > 1) {
        RCLCPP_FATAL(logger, "unexpected argument '%s'; this program takes ROS arguments only",
                     args[1].c_str());
        rclcpp::shutdown();
        return 1;
    }

    std::vector<std::unique_ptr<class_loader::ClassLoader>> loaders;
    std::vector<rclcpp_components::NodeInstanceWrapper> nodes;
    rclcpp::executors::MultiThreadedExecutor exec;
    rclcpp::NodeOptions options;
    int code = 0;
    try {
        const std::string lib_dir =
            ament_index_cpp::get_package_prefix("ouster_ros") + "/lib/";
        for (const auto& component : COMPONENTS) {
            auto loader =
                std::make_unique<class_loader::ClassLoader>(lib_dir + component.library);
            auto factory =
                loader->createInstance<rclcpp_components::NodeFactory>(component.factory);
            nodes.push_back(factory->create_node_instance(options));
            exec.add_node(nodes.back().get_node_base_interface());
            loaders.push_back(std::move(loader));
        }
    } catch (const std::exception& ex) {
        RCLCPP_FATAL(logger, "cannot load the recording playback components: %s", ex.what());
        code = 1;
    }

    if (code == 0) {
        RCLCPP_INFO(logger, "os_cloud and os_pcap loaded");
        exec.spin();
    }

    for (auto& node : nodes) {
        exec.remove_node(node.get_node_base_interface());
    }
    nodes.clear();    // the nodes (and their threads) go before their libraries are unloaded
    loaders.clear();
    rclcpp::shutdown();
    return code;
}
