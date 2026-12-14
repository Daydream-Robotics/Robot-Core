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
The MPC drives from main_ekf_'s pose (EkfLoop). While the EKF is unhealthy (link down, no samples) the drive holds 0 V.

Only rebuild after code changes; the program stays in build/.
For a clean rebuild: rm -rf build






