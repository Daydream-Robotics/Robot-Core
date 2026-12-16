#include "benchOdom.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>

#include "config/constants/lidarConstants.hpp"
#include "utils/mathHelpers.hpp"

namespace {

/**
 * @brief Reads the tUs, x, y and theta columns of an EKF log CSV.
 *
 * @param path File path.
 * @return std::vector<StampedPose> One pose per row, empty if the file or a column is missing.
 */
std::vector<StampedPose> readPoses(const std::string& path) {
    std::vector<StampedPose> out;
    std::ifstream in(path);
    std::string line;
    if (!std::getline(in, line)) {
        return out;
    }

    // column index of each header name
    std::map<std::string, std::size_t> column;
    std::stringstream header(line);
    for (std::string name; std::getline(header, name, ',');) {
        column[name] = column.size();
    }
    if (!column.count("tUs") || !column.count("x") || !column.count("y") || !column.count("theta")) {
        return out;
    }

    while (std::getline(in, line)) {
        std::vector<std::string> cells;
        std::stringstream row(line);
        for (std::string cell; std::getline(row, cell, ',');) {
            cells.push_back(cell);
        }
        if (cells.size() < column.size()) {
            continue;
        }
        StampedPose pose;
        pose.tUs = std::strtoll(cells[column["tUs"]].c_str(), nullptr, 10);
        pose.pose = Pose{std::atof(cells[column["x"]].c_str()), std::atof(cells[column["y"]].c_str()),
                         std::atof(cells[column["theta"]].c_str())};
        out.push_back(pose);
    }
    return out;
}

}

std::optional<OdomLog> readOdomLog(const std::string& dir) {
    OdomLog log;
    for (const StampedPose& row : readPoses(dir + "/odom.csv")) {
        // if a time repeats or goes back skip the row
        if (log.tUs.empty() || row.tUs > log.tUs.back()) {
            log.tUs.push_back(row.tUs);
            log.poses.push_back(row.pose);
        }
    }
    if (log.tUs.empty()) {
        std::fprintf(stderr, "%s/odom.csv: missing or no rows, pass the EKF log folder, logged with the brain enabled\n",
                     dir.c_str());
        return std::nullopt;
    }
    log.resets = readPoses(dir + "/reset.csv");
    return log;
}

std::optional<Pose> odomAt(const OdomLog& log, int64_t tUs) {
    if (tUs < log.tUs.front() || tUs > log.tUs.back()) {
        return std::nullopt;
    }
    const std::size_t b = static_cast<std::size_t>(std::lower_bound(log.tUs.begin(), log.tUs.end(), tUs) - log.tUs.begin());
    if (log.tUs[b] == tUs) {
        return log.poses[b];
    }
    const std::size_t a = b - 1;
    if (log.tUs[b] - log.tUs[a] > LIDAR_POSE_GAP_US) {
        return std::nullopt;
    }

    // blend the two rows around tUs, heading the short way round
    const double k = static_cast<double>(tUs - log.tUs[a]) / static_cast<double>(log.tUs[b] - log.tUs[a]);
    const Pose& pa = log.poses[a];
    const Pose& pb = log.poses[b];
    return Pose{pa.x + k * (pb.x - pa.x), pa.y + k * (pb.y - pa.y),
                utils::wrapAngle(pa.theta + k * utils::wrapAngle(pb.theta - pa.theta))};
}
