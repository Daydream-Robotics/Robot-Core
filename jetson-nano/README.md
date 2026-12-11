## At start (Installs):
sudo apt update
sudo apt upgrade -y
sudo apt install -y \
  python3-pip \
  python3-serial \
  git \
  cmake \
  build-essential \
  htop \
  screen \
  minicom

# apt's cmake on the Nano (Ubuntu 18.04) is 3.10; OSQP needs >= 3.18
pip3 install --user cmake
# check with: cmake --version   (if it still says 3.10, add ~/.local/bin to PATH)


## Set-up Serial:
sudo usermod -a -G dialout $USER
stty -F /dev/ttyACM1 raw -echo -onlcr
sudo reboot


## Get OSQP source (once per clone)
OSQP v1.0.0 and QDLDL v0.1.8 are pinned git submodules in external/ (Eigen is vendored in external/eigen).
git submodule update --init --recursive
(if copying onto the Nano instead of cloning, run this first, then copy both jetson-nano/ and shared/ keeping them side by side)


## Build and run program
cd jetson-nano
cmake -B build
cmake --build build -j4
./build/MPCController

The link (USB or RS-485, device, baud, DE GPIO) and the JerryIO path file are set in the [NANO] section of
shared/include/config/constants.h (the path file is relative to where the program runs).
The program runs the file's paths in order during each enabled autonomous period.
It needs a pose source: latestPose() in src/main.cpp has to return the EKF pose (until then the drive holds 0 V).

Only rebuild after code changes; the program stays in build/.
For a clean rebuild: rm -rf build

## C1 LiDAR setup

Set each `LidarConfig::device` to the corresponding link from
`ls -l /dev/serial/by-path/`. Keep each mount on its assigned USB port.
For an additional identity check, set `expectedSerial` to the 32 hex digits
logged by the driver for the physical C1. Verify the mount assignment first.
Linux requires this check when using a numbered ttyUSB or ttyACM device.
A mismatch prevents scanning and is checked again on every reconnect.

Set `LIDAR_0_INVERTED` or `LIDAR_1_INVERTED` for upside-down mounts.
Masks use clockwise bearings after inversion, before mounting yaw.
Check a target to the left of the sensor's forward axis at about −90°.

The reader waits up to 5 ms for SDK samples. It fits revolution boundaries
using SDK decode times and interpolates point times by acquisition order.
Calibrate `latencyUs` separately for residual transport delay. Standard mode
reports framing and angle failures through `standardErrors`. Only modes
with packet checksums can increment `checksumErrors`.

CMake patches a build copy of the SDK's Git HEAD. Local SDK edits are
ignored and left in place. A source export without Git metadata must be
unpatched. To run the regression test from this directory, use

```sh
cmake -S . -B build -DBUILD_TESTING=ON -DROBOTCORE_BUILD_LIDAR_DRIVER=ON
cmake --build build --target lidar_reliability_test
(cd build && ctest -R lidar_reliability --output-on-failure)
```

With the driver option off, the same test covers the portable transform.
