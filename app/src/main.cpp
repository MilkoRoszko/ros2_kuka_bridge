// kuka_gui - Dear ImGui control panel for the KUKA Agilus ROS 2 bridge.
//
//   kuka_gui [--config FILE] [--robot-ip IP] [--connect] [--sim] [--ros-args ...]
//
//   --connect   connect to the robot at start-up
//   --sim       start the built-in simulator and connect to it (127.0.0.1)
//
// Based on the official imgui example_glfw_opengl3.
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <GLFW/glfw3.h>

#include "gui_app.hpp"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "kuka_bridge/config.hpp"

#ifdef KUKA_BRIDGE_WITH_ROS2
#include <rclcpp/rclcpp.hpp>

#include "kuka_bridge/kuka_bridge_node.hpp"
#endif

namespace {

void glfwErrorCallback(int error, const char* description) {
  std::fprintf(stderr, "GLFW error %d: %s\n", error, description);
}

bool fileExists(const std::string& path) { return std::ifstream(path).good(); }

std::string findDefaultConfig() {
  const std::vector<std::string> candidates = {
      "config/kuka_bridge.yaml",
      "../config/kuka_bridge.yaml",
#ifdef KUKA_BRIDGE_SOURCE_CONFIG
      KUKA_BRIDGE_SOURCE_CONFIG,
#endif
  };
  for (const auto& c : candidates) {
    if (fileExists(c)) return c;
  }
  return {};
}

void usage() {
  std::cout << "usage: kuka_gui [--config FILE] [--robot-ip IP] [--connect] [--sim] [--ros-args ...]\n";
}

}  // namespace

int main(int argc, char** argv) {
  // --- arguments (everything after --ros-args belongs to ROS) ---
  std::string config_path;
  std::string robot_ip_override;
  bool auto_connect = false;
  bool start_sim = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--ros-args") break;
    if (arg == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else if (arg == "--robot-ip" && i + 1 < argc) {
      robot_ip_override = argv[++i];
    } else if (arg == "--connect") {
      auto_connect = true;
    } else if (arg == "--sim") {
      start_sim = true;
    } else if (arg == "-h" || arg == "--help") {
      usage();
      return 0;
    } else {
      std::cerr << "unknown argument: " << arg << "\n";
      usage();
      return 2;
    }
  }
  if (config_path.empty()) config_path = findDefaultConfig();

  kuka_bridge::BridgeConfig config;
  if (!config_path.empty()) {
    std::string error;
    std::vector<std::string> warnings;
    if (!kuka_bridge::loadConfigFile(config_path, config, &error, &warnings)) {
      std::cerr << error << "\n";
      return 1;
    }
    for (const auto& w : warnings) std::cerr << "warning: " << w << "\n";
  }
  if (!robot_ip_override.empty()) config.robot_ip = robot_ip_override;
  if (const std::string err = kuka_bridge::validate(config); !err.empty()) {
    std::cerr << "invalid configuration: " << err << "\n";
    return 1;
  }

  // --- window + ImGui ---
  glfwSetErrorCallback(glfwErrorCallback);
  if (!glfwInit()) return 1;
  const char* glsl_version = "#version 130";
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
  GLFWwindow* window = glfwCreateWindow(1600, 950, "KUKA Agilus - ROS 2 bridge", nullptr, nullptr);
  if (window == nullptr) {
    glfwTerminate();
    return 1;
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);  // vsync

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
  io.IniFilename = "kuka_gui.ini";  // window layout, in the working directory
  ImGui::StyleColorsDark();
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init(glsl_version);

  int exit_code = 0;
  {
    kuka_bridge::GuiApp app(config, config_path);

#ifdef KUKA_BRIDGE_WITH_ROS2
    rclcpp::init(argc, argv);
    std::shared_ptr<kuka_bridge::KukaBridgeNode> node;
    rclcpp::executors::SingleThreadedExecutor executor;
    std::thread ros_thread;
    try {
      node = std::make_shared<kuka_bridge::KukaBridgeNode>(rclcpp::NodeOptions(), app.client(), config);
      executor.add_node(node);
      ros_thread = std::thread([&executor] { executor.spin(); });
      app.attachRos(node);
    } catch (const std::exception& e) {
      std::cerr << "ROS 2 node failed to start: " << e.what() << "\n";
    }
#endif

    if (start_sim && app.startBuiltInSimulator()) auto_connect = true;
    if (auto_connect) app.connect();

    while (!glfwWindowShouldClose(window) && !app.quitRequested()) {
      glfwPollEvents();
      if (glfwGetWindowAttrib(window, GLFW_ICONIFIED) != 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }
      ImGui_ImplOpenGL3_NewFrame();
      ImGui_ImplGlfw_NewFrame();
      ImGui::NewFrame();

      app.draw();

      ImGui::Render();
      int width = 0;
      int height = 0;
      glfwGetFramebufferSize(window, &width, &height);
      glViewport(0, 0, width, height);
      glClearColor(0.10f, 0.11f, 0.13f, 1.0f);
      glClear(GL_COLOR_BUFFER_BIT);
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
      glfwSwapBuffers(window);
    }

    // Disconnect first so that no client callback can reach the ROS node.
    app.shutdown();
#ifdef KUKA_BRIDGE_WITH_ROS2
    app.detachRos();
    executor.cancel();
    if (ros_thread.joinable()) ros_thread.join();
    node.reset();
    rclcpp::shutdown();
#endif
  }

  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  glfwDestroyWindow(window);
  glfwTerminate();
  return exit_code;
}
