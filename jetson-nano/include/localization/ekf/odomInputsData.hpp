#pragma once

#include <cstdint>

/**
 * @brief One cycle of odometry increments, in robot units.
 *
 * Kept in its own std-only header so OdomEkf does not pull in SerialLink or BNO085.
 */
struct OdomInputs {
    int64_t tUs = 0; ///< end of this cycle, Nano steady_clock (us)
    double dt = 0.0; ///< seconds since the previous OdomInputs

    double dsPar = 0.0; ///< parallel tracking wheel travel (in)
    double dsPerp = 0.0; ///< perpendicular tracking wheel travel, positive along +X at heading 0 (in)
    double dsLeft = 0.0; ///< left drive travel from IMEs (in)
    double dsRight = 0.0; ///< right drive travel from IMEs (in)
    double dTheta = 0.0; ///< IMU heading change, CW+ (rad)

    bool parValid = false; ///< dsPar can be used this cycle
    bool perpValid = false; ///< dsPerp can be used this cycle
    bool imeLeftValid = false; ///< dsLeft can be used this cycle
    bool imeRightValid = false; ///< dsRight can be used this cycle
    bool imuValid = false; ///< dTheta can be used this cycle
};
