// mscal-gui — Wave 0a hello window.
//
// Opens a single GLFW window, initializes ImGui with the GLFW + OpenGL3
// backends, and renders an empty dockspace. No panels, no data, no calls
// into mscal_core beyond reading the capabilities header.
//
// Real panels arrive in M8 (IMU + report) and M9 (camera).

#include <cstdio>
#include <cstdlib>

#include <GLFW/glfw3.h>

#include <imgui.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>

#include <mscal/capabilities.hpp>

namespace {

void glfw_error_callback(int error, const char* description) {
  std::fprintf(stderr, "[glfw] error %d: %s\n", error, description);
}

}  // namespace

int main() {
  glfwSetErrorCallback(&glfw_error_callback);

  if (!glfwInit()) {
    std::fprintf(stderr, "Failed to initialize GLFW.\n");
    return EXIT_FAILURE;
  }

  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);

  GLFWwindow* window = glfwCreateWindow(
      1280, 800, "mscal-gui (Wave 0a scaffold)", nullptr, nullptr);
  if (!window) {
    glfwTerminate();
    std::fprintf(stderr, "Failed to create GLFW window.\n");
    return EXIT_FAILURE;
  }

  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO& io = ImGui::GetIO();
  io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
#ifdef IMGUI_HAS_DOCK
  io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
#endif

  ImGui::StyleColorsDark();

  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init("#version 150");

  while (!glfwWindowShouldClose(window)) {
    glfwPollEvents();

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

#ifdef IMGUI_HAS_DOCK
    ImGui::DockSpaceOverViewport(ImGui::GetMainViewport()->ID,
                                 ImGui::GetMainViewport());
#endif

    if (ImGui::Begin("mscal")) {
      ImGui::TextUnformatted("mscal-gui Wave 0a scaffold");
      ImGui::Separator();
      ImGui::Text("version              : %s", MSCAL_VERSION_STRING);
      ImGui::Text("MSCAL_WITH_GUI       : %d", MSCAL_WITH_GUI);
      ImGui::Text("MSCAL_WITH_APRILGRID : %d", MSCAL_WITH_APRILGRID);
      ImGui::Text("MSCAL_WITH_CERES     : %d", MSCAL_WITH_CERES);
      ImGui::Text("MSCAL_USE_SYSTEM_DEPS: %d", MSCAL_USE_SYSTEM_DEPS);
    }
    ImGui::End();

    ImGui::Render();
    int display_w = 0;
    int display_h = 0;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(0.10f, 0.11f, 0.13f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    glfwSwapBuffers(window);
  }

  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();

  glfwDestroyWindow(window);
  glfwTerminate();
  return EXIT_SUCCESS;
}
