#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <resource_retriever/exception.hpp>
#include <resource_retriever/retriever.hpp>
#include <resource_retriever_service/resource_retriever_service.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("robot_resource_server");
  resource_retriever::Retriever retriever;
  constexpr std::array<const char *, 4> paths = {
    "zebra_zero/urdf/ZebraBase.stl",
    "zebra_zero/urdf/ZebraLinkOne.stl",
    "zebra_zero/urdf/ZebraLinkTwo.stl",
    "zebra_zero/urdf/ZebraLinkThree.stl",
  };

  std::unordered_map<std::string, std::vector<uint8_t>> resources;
  for (const auto * path : paths) {
    const std::string uri = std::string("package://") + path;
    try {
      auto resource = retriever.get_shared(uri);
      if (!resource) {
        RCLCPP_ERROR(node->get_logger(), "Failed to retrieve mesh %s", uri.c_str());
        rclcpp::shutdown();
        return 1;
      }
      resources.emplace(path, resource->data);
      resources.emplace(uri, resource->data);
    } catch (const resource_retriever::Exception & error) {
      RCLCPP_ERROR(node->get_logger(), "Failed to retrieve mesh %s: %s", uri.c_str(), error.what());
      rclcpp::shutdown();
      return 1;
    }
  }

  auto service = resource_retriever_service::ResourceRetrieverService::Create(*node);
  service->SetResourceData(std::move(resources));
  rclcpp::spin(node);
  service.reset();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
