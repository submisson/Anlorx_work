#!/usr/bin/env python3
"""Ubuntu 22.04 / ROS 2 Humble 清理工具。先确保车辆已安全停车。
预览  python3 stop_ros2.py --dry-run --gazebo
执行  python3 stop_ros2.py --yes --gazebo
仅限本机当前用户，覆盖所有 ROS_DOMAIN_ID，无需 source。
"""
import argparse
from collections import defaultdict
import os
from pathlib import Path
import re
import signal
import sys
import time

PROC = Path("/proc")
ROS_PROGRAMS = {
    "ros2", "_ros2_daemon", "ros2-daemon", "rviz2", "ros2_control_node",
    "component_container", "component_container_mt", "component_container_isolated",
}
GAZEBO = {"gazebo", "gzserver", "gzclient"}
# Loaded libraries identify orphaned nodes even without --ros-args.
ROS_LIBRARY = re.compile(
    rb"/(?:librcl|librclcpp|_rclpy_pybind11[^/ ]*|libgazebo_ros_[^/ ]+)\.so(?:\.| |$)", re.M
)


def identity(pid):
    # The comm field may contain spaces and parentheses. State is field 3.
    fields = (PROC / str(pid) / "stat").read_bytes().rsplit(b") ", 1)[1].split()
    return int(fields[1]), int(fields[19]), fields[0]  # ppid, starttime, state


def protected_pids():
    protected = {0, 1}
    pid = os.getpid()
    while pid not in protected:
        protected.add(pid)
        pid = identity(pid)[0]
    return protected


def classify(path, argv, gazebo):
    name = os.path.basename(argv[0])
    if re.fullmatch(r"python(?:\d+(?:\.\d+)?)?", name):
        args = argv[1:]
        while args and args[0] in {"-u", "-B", "-s", "-O", "-E", "-I"}:
            args = args[1:]
        if len(args) >= 2 and args[0] == "-c":
            if re.search(r"\b(?:from|import)\s+ros2cli\.daemon\b", args[1]):
                return "ROS 2 daemon"
        elif len(args) >= 2 and args[0] == "-m":
            if args[1] in {"ros2cli", "ros2cli.cli", "ros2launch", "four_ws_gazebo.spawn_four_ws"}:
                return args[1]
        elif args and not args[0].startswith("-"):
            name = os.path.basename(args[0])
    if name in ROS_PROGRAMS:
        return name
    if name in GAZEBO and (gazebo or any("libgazebo_ros_" in a for a in argv[1:])):
        return name
    if "--ros-args" in argv[1:] and name not in {"bash", "sh", "zsh", "dash", "fish"}:
        return name + " (ROS 参数)"
    try:
        if ROS_LIBRARY.search((path / "maps").read_bytes()):
            return name + " (ROS 库)"
    except PermissionError:
        pass
    return None


def scan(uid, protected, tracked, gazebo):
    """Track descendants even after their launch parent exits."""
    children = defaultdict(list)
    found = {}
    for path in PROC.iterdir():
        if not path.name.isdigit():
            continue
        pid = int(path.name)
        try:
            if pid in protected or path.stat().st_uid != uid:
                continue
            parent, start, state = identity(pid)
            if state in (b"Z", b"X"):
                continue
            key = pid, start
            argv = [os.fsdecode(a) for a in (path / "cmdline").read_bytes().split(b"\0") if a]
            if not argv:
                continue
            children[parent].append((key, os.path.basename(argv[0])))
            reason = tracked.get(key) or classify(path, argv, gazebo)
            if reason:
                found[key] = reason
        except (ProcessLookupError, FileNotFoundError, PermissionError):
            continue

    pending = list(found)
    while pending:
        pid, _ = pending.pop()
        for key, name in children[pid]:
            if key not in found:
                found[key] = f"{name} (子进程，父 PID {pid})"
                pending.append(key)
    return found


def send(key, uid, sig):
    pid, start = key
    try:
        # Pin the process before rechecking start time to guard against PID reuse.
        fd = os.pidfd_open(pid)
        try:
            if (PROC / str(pid)).stat().st_uid == uid and identity(pid)[1] == start:
                signal.pidfd_send_signal(fd, sig)
        finally:
            os.close(fd)
    except (ProcessLookupError, FileNotFoundError):
        pass
    except PermissionError:
        print(f"权限不足，无法向 PID {pid} 发送 {sig.name}", file=sys.stderr)


def show(targets):
    for (pid, _), reason in sorted(targets.items()):
        print(f"  {pid:7d}  {reason}")


def shutdown(uid, protected, targets, gazebo):
    stages = [(signal.SIGINT, 5.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 2.0)]
    quiet_since = None
    for sig, timeout in stages:
        sent = set()
        start = time.monotonic()
        if targets:
            print(f"{sig.name} 阶段开始，当前剩余 {len(targets)} 个进程", flush=True)
        while time.monotonic() - start < timeout:
            for key, reason in targets.items():
                if key in sent:
                    continue
                # Give the launch process a chance to propagate Ctrl+C first.
                if sig == signal.SIGINT and reason != "ros2" and time.monotonic() - start < 0.8:
                    continue
                send(key, uid, sig)
                sent.add(key)
            time.sleep(0.2)
            targets = scan(uid, protected, targets, gazebo)
            if targets:
                quiet_since = None
            elif quiet_since is None:
                quiet_since = time.monotonic()
            elif time.monotonic() - quiet_since >= 0.6:
                return {}
    return targets


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="仅列出目标（默认）")
    mode.add_argument("-y", "--yes", action="store_true", help="执行清理，必要时强制终止")
    parser.add_argument("--gazebo", action="store_true", help="同时清理独立 Gazebo Classic")
    args = parser.parse_args()
    if sys.platform != "linux" or not (PROC / "self/stat").exists():
        parser.error("请在 Ubuntu 主机运行此脚本")
    if args.yes and not (hasattr(os, "pidfd_open") and hasattr(signal, "pidfd_send_signal")):
        parser.error("执行清理需要 Ubuntu 22.04 的系统 Python 3.10 和支持 pidfd 的内核")
    uid = os.getuid()
    if uid == 0 and os.environ.get("SUDO_UID"):
        uid = int(os.environ["SUDO_UID"])
    protected = protected_pids()
    targets = scan(uid, protected, {}, args.gazebo)
    if not targets:
        print(f"UID {uid} 未发现匹配的 ROS 2 进程。")
        return 0
    print(f"UID {uid}，全部 ROS 域，共 {len(targets)} 个目标")
    show(targets)
    if not args.yes:
        print("仅预览，未发送信号。确认车辆安全并核对列表后，加 --yes 执行。")
        return 0
    remaining = shutdown(uid, protected, targets, args.gazebo)
    if remaining:
        print("仍有残留或进程被自动重启，请检查 systemd、容器或启动器。")
        show(remaining)
        return 1
    print("清理完成，复查未发现匹配进程。")
    return 0


if __name__ == "__main__":
    sys.exit(main())

