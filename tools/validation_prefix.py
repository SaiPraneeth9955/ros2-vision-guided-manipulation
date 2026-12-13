#!/usr/bin/env python3
"""Stage the official integration dependencies in a local validation prefix."""

import os
from pathlib import Path
import shlex
import subprocess
import sys


PACKAGES = [
    "moveit-ros-move-group", "moveit-ros-planning-interface", "moveit-ros-visualization",
    "moveit-planners-ompl", "moveit-kinematics", "moveit-simple-controller-manager",
    "gz-ros2-control", "joint-trajectory-controller", "joint-state-broadcaster",
]


def main():
    directory = Path.home() / ".cache" / "vision-arm-dependencies"
    debs = directory / "debs"
    prefix = directory / "prefix"
    debs.mkdir(parents=True, exist_ok=True)
    prefix.mkdir(parents=True, exist_ok=True)
    apt_packages = [f"ros-jazzy-{package}" for package in PACKAGES]
    planned = subprocess.check_output(
        ["apt-get", "-s", "--no-install-recommends", "install", *apt_packages], text=True,
    )
    changes = [line for line in planned.splitlines() if line.startswith("Inst ")]
    (directory / "resolved_packages.txt").write_text("\n".join(changes) + "\n")
    downloads = []
    for change in changes:
        name = change.split()[1]
        version = change.split("(", 1)[1].split()[0]
        downloads.append(f"{name}={version}")
    if downloads:
        subprocess.run(["apt-get", "-o", "Acquire::Retries=1", "download", *downloads],
                       cwd=debs, check=True)
    for package in sorted(debs.glob("*.deb")):
        marker = debs / (package.name + ".extracted")
        if not marker.exists():
            subprocess.run(["dpkg-deb", "-x", package, prefix], check=True)
            marker.touch()
    ros = prefix / "opt/ros/jazzy"
    usr = prefix / "usr"
    exports = {
        "AMENT_PREFIX_PATH": [ros, Path("/opt/ros/jazzy")],
        "CMAKE_PREFIX_PATH": [ros, usr, Path("/opt/ros/jazzy")],
        "LD_LIBRARY_PATH": [ros / "lib", ros / "lib/x86_64-linux-gnu", usr / "lib/x86_64-linux-gnu"],
        "GZ_SIM_SYSTEM_PLUGIN_PATH": [ros / "lib"],
        "PKG_CONFIG_PATH": [ros / "lib/pkgconfig", usr / "lib/x86_64-linux-gnu/pkgconfig"],
        "PATH": [ros / "bin", usr / "bin"],
        "PYTHONPATH": [ros / "lib/python3.12/site-packages", ros / "local/lib/python3.12/dist-packages",
                       usr / "lib/python3/dist-packages"],
        "CPLUS_INCLUDE_PATH": [usr / "include"],
        "LIBRARY_PATH": [usr / "lib/x86_64-linux-gnu"],
    }
    # Boost's component configs may be staged while the toolset helper is installed system-wide.
    system_cmake = Path("/usr/lib/x86_64-linux-gnu/cmake")
    staged_cmake = usr / "lib/x86_64-linux-gnu/cmake"
    for helper in system_cmake.glob("BoostDetectToolset-*.cmake"):
        destination = staged_cmake / helper.name
        if staged_cmake.is_dir() and not destination.exists():
            destination.symlink_to(helper)
    shell = directory / "env.sh"
    shell.write_text("".join(
        f"export {key}={shlex.quote(os.pathsep.join(str(value) for value in paths))}${{{key}:+:${key}}}\n"
        for key, paths in exports.items()
    ))
    print(f"Temporary dependency environment: {shell}", flush=True)
    if len(sys.argv) > 1:
        subprocess.run(
            ["bash", "-c", 'source /opt/ros/jazzy/setup.bash; source "$1"; shift; exec "$@"',
             "validation", shell, *sys.argv[1:]], check=True,
        )


if __name__ == "__main__":
    main()
