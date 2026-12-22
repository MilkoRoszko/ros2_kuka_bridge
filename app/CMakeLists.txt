# ---------------------------------------------------------------------------
# app/ - Dear ImGui desktop application (GLFW + OpenGL 3)
#
# Dear ImGui source is taken from (first match wins):
#   1. -DKUKA_IMGUI_DIR=/path/to/imgui
#   2. app/external/imgui        (git submodule add https://github.com/ocornut/imgui app/external/imgui)
#   3. downloaded by FetchContent (needs network at configure time)
# GLFW: system package (apt install libglfw3-dev) or downloaded by FetchContent.
# ---------------------------------------------------------------------------
include(FetchContent)

set(KUKA_IMGUI_DIR "" CACHE PATH "Path to a local Dear ImGui checkout (optional)")
set(KUKA_IMGUI_TAG "v1.91.8" CACHE STRING "Dear ImGui git tag used by FetchContent")

find_package(OpenGL REQUIRED)

# --- GLFW ------------------------------------------------------------------
find_package(glfw3 3.3 QUIET)
if(NOT glfw3_FOUND)
  message(STATUS "GLFW not found on the system - fetching GLFW 3.4")
  set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
  FetchContent_Declare(glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG 3.4
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(glfw)
endif()

# --- Dear ImGui ------------------------------------------------------------
if(KUKA_IMGUI_DIR)
  set(IMGUI_SOURCE_DIR ${KUKA_IMGUI_DIR})
elseif(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/imgui.h)
  set(IMGUI_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui)
else()
  message(STATUS "Fetching Dear ImGui ${KUKA_IMGUI_TAG}")
  FetchContent_Declare(imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG ${KUKA_IMGUI_TAG}
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(imgui)  # imgui has no CMakeLists - this only downloads it
  set(IMGUI_SOURCE_DIR ${imgui_SOURCE_DIR})
endif()
if(NOT EXISTS ${IMGUI_SOURCE_DIR}/imgui.h)
  message(FATAL_ERROR "Dear ImGui not found in '${IMGUI_SOURCE_DIR}'")
endif()

add_library(imgui STATIC
  ${IMGUI_SOURCE_DIR}/imgui.cpp
  ${IMGUI_SOURCE_DIR}/imgui_draw.cpp
  ${IMGUI_SOURCE_DIR}/imgui_tables.cpp
  ${IMGUI_SOURCE_DIR}/imgui_widgets.cpp
  ${IMGUI_SOURCE_DIR}/imgui_demo.cpp
  ${IMGUI_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${IMGUI_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui SYSTEM PUBLIC ${IMGUI_SOURCE_DIR} ${IMGUI_SOURCE_DIR}/backends)
target_link_libraries(imgui PUBLIC glfw OpenGL::GL ${CMAKE_DL_LIBS})

# --- application -----------------------------------------------------------
add_executable(kuka_gui
  src/main.cpp
  src/gui_app.cpp
  src/gamepad.cpp
)
target_link_libraries(kuka_gui PRIVATE imgui kuka_comm)
target_compile_options(kuka_gui PRIVATE ${KUKA_WARNINGS})
target_compile_definitions(kuka_gui PRIVATE
  KUKA_BRIDGE_SOURCE_CONFIG="${PROJECT_SOURCE_DIR}/config/kuka_bridge.yaml")

if(KUKA_BUILD_SIM)
  target_link_libraries(kuka_gui PRIVATE kuka_sim)
  target_compile_definitions(kuka_gui PRIVATE KUKA_GUI_WITH_SIM=1)
endif()

if(KUKA_HAVE_ROS2)
  target_link_libraries(kuka_gui PRIVATE kuka_ros)  # defines KUKA_BRIDGE_WITH_ROS2
endif()

install(TARGETS kuka_gui RUNTIME DESTINATION ${KUKA_INSTALL_BIN_DIR})
