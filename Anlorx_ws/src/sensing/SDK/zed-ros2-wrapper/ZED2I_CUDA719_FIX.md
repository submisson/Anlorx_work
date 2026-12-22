# ZED 2i / SDK 5.6.1: topics exist but no frames (CUDA 719)

This is a diagnostic compatibility patch, not a confirmed repair of the SDK or GPU.
The submitted log shows successful camera initialization and topic creation, then repeated CUDA error 719. CPU buffer transport and DEPTH_MODE::NONE do not remove the SDK's GPU dependency.

Changes:
- Stereo component parameter `general.force_grab` (default false globally, true in zed2i.yaml) chooses the existing grab(runtime) path instead of read() even for image-only operation. Depth stays disabled in the image-only profile. The change is reversible and does not change the capture/publish threading model.
- Add a throttled SDK return-code diagnostic for left/RGB rectified image retrieval.
- Add a standalone SDK probe for grab and read in separate processes.
- Keep the earlier RGB-D override file. Do not use it until image capture works.

Build the modified component (not just the wrapper config):

```bash
cd ~/Anlorx_work/Anlorx_ws
colcon build --symlink-install --packages-select zed_components zed_wrapper
source install/setup.bash
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i enable_ipc:=false
```

Expected startup parameter: `Force SDK grab(): TRUE`. In another sourced terminal:

```bash
ros2 topic echo /zed/zed_node/rgb/color/rect/image --once --no-arr --qos-reliability best_effort
```

Stop the wrapper before running the standalone test (camera is exclusive). From the repository root:

```bash
cmake -S diagnostics/zed_sdk_probe -B /tmp/zed-sdk-probe-build
cmake --build /tmp/zed-sdk-probe-build -j2
/tmp/zed-sdk-probe-build/zed_sdk_probe grab
/tmp/zed-sdk-probe-build/zed_sdk_probe read
```

Each process tests 120 frames and exits nonzero on failure. If both fail with CUDA 719, investigate SDK/GPU/driver rather than editing ROS topics. NVIDIA specifies that a launch failure leaves the process inconsistent; stop and relaunch rather than retrying in the same process. If only read fails, keep force_grab=true. If both pass, compare wrapper IPC off/on and inspect SDK retrieval logs. If needed, use `CUDA_LAUNCH_BLOCKING=1` before the launch for diagnostics only.

Collect hardware information:

```bash
nvidia-smi
nvidia-smi --query-gpu=name,driver_version,compute_cap --format=csv
nvcc --version
cat /etc/os-release
lsusb -t
sudo journalctl -k -b | grep -Ei 'NVRM|Xid|GPU has fallen|CUDA' | tail -50
/usr/local/zed/tools/ZED_Diagnostic
```

SDK 5.6 requires compute capability >= 7.5. Compare the SDK installer CUDA variant with the driver and libraries. The CUDA version in nvidia-smi is the driver-supported maximum, not the installed toolkit version. No hardware/SDK/ROS build was available in the editing environment; the patch and probe have not been compiled or run against real hardware.
