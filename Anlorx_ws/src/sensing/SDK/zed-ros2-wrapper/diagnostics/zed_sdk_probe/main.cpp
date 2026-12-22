#include <sl/Camera.hpp>
#include <cuda_runtime_api.h>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
  const std::string mode = argc > 1 ? argv[1] : "grab";
  if (argc > 2 || (mode != "grab" && mode != "read")) {
    std::cerr << "Usage: zed_sdk_probe [grab|read]\n";
    return 2;
  }
  sl::Camera zed;
  sl::InitParameters init;
  init.camera_resolution = sl::RESOLUTION::HD720;
  init.camera_fps = 30;
  init.depth_mode = sl::DEPTH_MODE::NONE;
  init.sdk_verbose = 1;
  auto status = zed.open(init);
  if (status != sl::ERROR_CODE::SUCCESS) {
    std::cerr << "open: " << sl::toString(status).c_str() << '\n';
    return 1;
  }
  sl::RuntimeParameters runtime;
  runtime.enable_depth = false;
  sl::Mat image;
  int good = 0;
  for (int i = 0; i < 120; ++i) {
    status = mode == "grab" ? zed.grab(runtime) : zed.read();
    if (status != sl::ERROR_CODE::SUCCESS) {
      std::cerr << mode << " frame " << i << ": " << sl::toString(status).c_str() << '\n';
      break;
    }
    status = zed.retrieveImage(image, sl::VIEW::LEFT, sl::MEM::CPU);
    if (status != sl::ERROR_CODE::SUCCESS || image.getWidth() == 0 || image.getHeight() == 0) {
      std::cerr << "retrieveImage frame " << i << ": " << sl::toString(status).c_str() << '\n';
      break;
    }
    // Diagnostic synchronization only; do not insert this into the production frame loop.
    const auto cuda_status = cudaDeviceSynchronize();
    if (cuda_status != cudaSuccess) {
      std::cerr << "CUDA " << static_cast<int>(cuda_status) << ": " << cudaGetErrorString(cuda_status) << '\n';
      break;
    }
    ++good;
    if (good == 1 || good % 30 == 0) {
      std::cout << mode << ": " << good << " frames, " << image.getWidth() << 'x' << image.getHeight() << std::endl;
    }
  }
  image.free();
  zed.close();
  std::cout << "successful frames: " << good << "/120\n";
  return good == 120 ? 0 : 1;
}
