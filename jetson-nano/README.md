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
cmake -B build -DROBOTCORE_ROBOT=15
cmake --build build -j4
(ROBOTCORE_ROBOT picks the robot's constants, 15 or 24, 15 if left out. The build folder keeps it, so it's only needed when setting up build/ or switching robots)
./build/MPCController

The link (USB or RS-485, device, baud, DE GPIO) and the JerryIO path file are set in
shared/include/config/constants/nanoConstants.hpp (the path file is relative to where the program runs).
The program runs the file's paths in order during each enabled autonomous period.
The MPC drives from main_ekf_'s pose (EkfLoop). While the EKF is unhealthy (link down, no samples) the drive holds 0 V.

Only rebuild after code changes; the program stays in build/.
For a clean rebuild: rm -rf build

## C1 LiDAR setup

`LidarLocalization` (perception/lidar/lidarLocalization.hpp) owns the maps, the pose
buffer, the pipeline, both C1 drivers and the 10 Hz registration thread. It runs when
`LIDAR_ENABLED` is on, the static map loads and the driver is built (Slamtec SDK
present), and prints at startup whether LiDAR localization is on, or why not.

Set `LIDAR_0_DEVICE` (sensor A) and `LIDAR_1_DEVICE` (sensor B) in
lidarConstants.hpp to the links from `ls -l /dev/serial/by-id/`. An empty
device skips that sensor. A by-id link follows its C1's adapter to whichever USB port it's in.
For an additional identity check, set `LIDAR_0_SERIAL` / `LIDAR_1_SERIAL` to the
32 hex digits logged by the driver for the physical C1. Verify the mount assignment first.
Linux requires this check when using a numbered ttyUSB or ttyACM device.
A mismatch prevents scanning and is checked again on every reconnect.

Set `LIDAR_0_INVERTED` or `LIDAR_1_INVERTED` for upside-down mounts.
Masks use clockwise bearings after inversion, before mounting yaw.
Check a target to the left of the sensor's forward axis at about −90°.

The reader waits up to 5 ms for SDK samples. It fits revolution boundaries
using SDK decode times and interpolates point times by acquisition order.
Calibrate `LIDAR_0_LATENCY_US` / `LIDAR_1_LATENCY_US` separately for residual transport delay. Standard mode
reports framing and angle failures through `standardErrors`. Only modes
with packet checksums can increment `checksumErrors`.

CMake patches a build copy of the SDK's Git HEAD. Local SDK edits are
ignored and left in place. A source export without Git metadata must be
unpatched.
