#include "perception/lidar/lidarExtrinsics.hpp"
#ifdef TEST_LIDAR_DRIVER
#include "perception/lidar/lidarDriver.hpp"
#endif

#include <stdexcept>

static void check(bool ok) {
    if (!ok) throw std::runtime_error("LiDAR reliability check failed");
}

#ifdef TEST_LIDAR_DRIVER
struct LidarDriverTest {
    static void run() {
        LidarConfig config;
        config.minPoints = 3;
        config.latencyUs = 50;
        LidarDriver driver(config);
        driver.m_usPerSample = 200;
        for (int direction : {-1, 1}) {
            driver.resetSweepState();
            check(driver.fitSyncTime(0, 100000) == 99950);
            check(driver.fitSyncTime(500, 200000) == 199950);
            check(driver.fitSyncTime(1000, 300000 + direction * 5000) == 299950);
            check(driver.fitSyncTime(1500, 400000 + direction * 5000) == 399950 + direction * 5000);
        }

        driver.resetSweepState();
        Scan scan;
        driver.m_onScan = [&](const Scan& result) { scan = result; };
        sl_lidar_response_measurement_node_hq_t nodes[501]{};
        sl_u64 times[501]{};
        times[0] = 100000;
        times[500] = 200000;
        nodes[0].flag = nodes[500].flag = SL_LIDAR_RESP_HQ_FLAG_SYNCBIT;
        for (int i : {0, 1, 250}) {
            nodes[i].dist_mm_q2 = 4000;
            nodes[i].quality = 20;
        }
        nodes[1].angle_z_q14 = 65535; // just behind sync
        nodes[250].angle_z_q14 = 32768;
        driver.onSamples(nodes, times, 501, 250000);
        check(scan.points.size() == 3);
        check(scan.points[0].stampUs == 99950);
        check(scan.points[1].stampUs == 100150);
        check(scan.points[2].stampUs == 149950);
        check(scan.tEndUs == 199950);
    }
};
#endif

int main() {
    LidarMount mount;
    mount.rMaxIn = 100;
    mount.blockedBearings.push_back({-1.6, -1.5});
    Scan scan;
    scan.points.push_back({10, 1.57, 42, 10});
    check(LidarTransform(mount).toRobotFrame(scan).points.at(0).xIn > 9.9);
    mount.inverted = true;
    check(LidarTransform(mount).toRobotFrame(scan).points.empty());
    mount.blockedBearings.clear();
    check(LidarTransform(mount).toRobotFrame(scan).points.at(0).xIn < -9.9);
#ifdef TEST_LIDAR_DRIVER
    LidarDriverTest::run();
#endif
}
