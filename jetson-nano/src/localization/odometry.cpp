#include "jetson-nano/include/localization/odometry.hpp"
#include "shared/include/utils/mathHelpers.hpp"

#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>
#include <thread>
#include <vector>


static std::optional<double>
averageMotorDelta(const std::vector<std::optional<double>> &previous,
                  const std::vector<std::optional<double>> &current) {

    // The motor groups must have matching sizes
    if (previous.size() != current.size()) {
        return std::nullopt;
    }

    double sum = 0.0;
    size_t validCount = 0;

    for (size_t i = 0; i < current.size(); i++) {
        // Only compare motors with two valid readings
        if (!previous[i].has_value() || !current[i].has_value()) {
            continue;
        }

        sum += current[i].value() - previous[i].value();
        validCount++;
    }

    // No motors could be compared
    if (validCount == 0) {
        return std::nullopt;
    }

    return sum / static_cast<double>(validCount);
}

// Distance a tracking wheel moved between two readings, in inches.
// A failed read is PROS_ERR, so the first good read after a reconnect gives 0
// travel and becomes the new baseline.
static double trackingWheelTravel(double curr, double prev, double diameter) {
    if (curr == PROS_ERR || prev == PROS_ERR) {
        return 0.0;
    }
    // rotation sensor position is in centidegrees
    return ((curr - prev) / 36000.0) * diameter * std::numbers::pi;
}

Odometry::Odometry(OdomConfig config, const SerialLink &serialLink)
    : m_config(config), m_serialLink(serialLink) {}

void Odometry::updatePose(const OdomInputs &inputs) {
    // Read motor encoders every update as IMU backup
    DriveTravelResult motorResult = getDriveEncoderTravel(inputs);

    // Check tracking wheels for if they are the movement source
    WheelTravelResult wheelResult;

    // whether each axis comes from its tracking wheel this update. without it,
    // forward travel comes from the drive encoders and sideways travel is taken
    // as 0
    bool parallelFromWheel = false;
    bool perpendicularFromWheel = false;

    if (!m_config.useMotorEncoders) {
        wheelResult = getOdomWheelTravel(inputs);

        m_lastWheelError = wheelResult.error;

        parallelFromWheel =
            wheelResult.error == OdomError::NONE ||
            wheelResult.error == OdomError::PERPENDICULAR_WHEEL_ERROR;
        perpendicularFromWheel =
            wheelResult.error == OdomError::NONE ||
            wheelResult.error == OdomError::PARALLEL_WHEEL_ERROR;
    }
        // forward travel needs the drive encoders when they are the source or
        // the parallel wheel is down
        if (!parallelFromWheel && motorResult.error != OdomError::NONE) {
            m_lastOdomError = OdomError::MOTOR_ENCODER_ERROR;
            return;
        }

        double encoderHeading = 0.0;

        bool encoderHeadingAvailable =
            motorResult.error == OdomError::NONE && m_driveEncodersReady &&
            std::isfinite(m_config.driveTrackWidth) &&
            m_config.driveTrackWidth > 0.0;

        // raw heading is CCW positive, so turning left (right side further than
        // left) is positive
        if (encoderHeadingAvailable) {
            encoderHeading =
                (motorResult.rightInches - motorResult.leftInches) /
                m_config.driveTrackWidth;
        }

        YawResult yawResult = getIMUYaw();

        if (yawResult.error != OdomError::NONE) {

            // IMU may have lost its original heading reference
            if (yawResult.error != OdomError::IMU_COMMUNICATION_ERROR) {
                m_imuNeedsRebase = true;
            }

            if (!encoderHeadingAvailable && m_initialized) {
                m_lastOdomError = yawResult.error;
                return;
            }
        }

        double theta_rad;

        if (yawResult.error == OdomError::NONE) {
            theta_rad = utils::wrapAngle(yawResult.yaw);

            if (m_usingEncoderHeading && m_initialized) {
                // Estimate movement during this final encoder interval
                double recoveryDelta =
                    encoderHeadingAvailable ? encoderHeading : 0.0;

                double estimatedTheta =
                    utils::wrapAngle(m_prevTheta + recoveryDelta);

                if (m_imuNeedsRebase) {
                    // ! m_mutex.take();

                    m_headingOffset = utils::wrapAngle(
                        m_headingOffset +
                        utils::wrapAngle(estimatedTheta - theta_rad));

                    // ! m_mutex.give();
                }

                // Preserve the actual rotation during this update
                m_prevTheta = utils::wrapAngle(theta_rad - recoveryDelta);

                m_usingEncoderHeading = false;
            }

            m_imuNeedsRebase = false;
        } else {
            m_usingEncoderHeading = true;
            theta_rad = utils::wrapAngle(m_prevTheta + encoderHeading);
        }

        if (!m_initialized) {
            m_prevTheta = theta_rad;
            m_lastRawTheta = theta_rad;

            if (yawResult.error != OdomError::NONE && !encoderHeadingAvailable){
                m_lastOdomError = yawResult.error;
                return;
            }

            m_usingEncoderHeading = (yawResult.error != OdomError::NONE);
            m_lastOdomError = m_usingEncoderHeading ? OdomError::IMU_FALLBACK
                                                    : OdomError::NONE;
            m_initialized = true;
            return;
        }

        // Calculate distance travelled by the drive encoders or tracking
        // wheels, per axis
        WheelLengths arcs{0.0, 0.0};

        if (parallelFromWheel) {
            arcs.parallel = wheelResult.travel.parallel;
        } else {
            arcs.parallel =
                (motorResult.leftInches + motorResult.rightInches) / 2.0;
        }

        if (perpendicularFromWheel) {
            arcs.perpendicular = wheelResult.travel.perpendicular;
        }

        // Determine change in heading
        double del_theta = utils::wrapAngle(theta_rad - m_prevTheta);

        // Select the correct parallel offset for the active movement source
        const double activeParallelOffset =
            parallelFromWheel ? m_config.parallelTrackingWheelOffset
                              : m_config.driveEncoderOffset;

        // Determine change in local x and local y
        double dx_local = arcs.parallel - (del_theta * activeParallelOffset);
        double dy_local = arcs.perpendicular;

        // Perpendicular offset correction applies only to travel the
        // perpendicular wheel measured
        if (perpendicularFromWheel) {
            dy_local += del_theta * m_config.perpendicularTrackingWheelOffset;
        }

        // Arc-length, chord-length correction
        double chordFactor = 1.0;
        if (std::abs(del_theta) > 1e-9) {
            chordFactor = 2.0 * std::sin(del_theta / 2.0) / del_theta;
        }
        dx_local *= chordFactor;
        dy_local *= chordFactor;

        // Increment position and angle by calculated changes
        // ! m_mutex.take();
        // math angle (0 = +x, CCW positive) at the middle of this update
        double theta_mid =
            utils::wrapAngle(m_prevTheta + m_headingOffset + del_theta / 2.0);

        // Compute change in x and y based on heading and local changes (local
        // +x forward, +y left)
        double del_x =
            std::cos(theta_mid) * dx_local - std::sin(theta_mid) * dy_local;
        double del_y =
            std::sin(theta_mid) * dx_local + std::cos(theta_mid) * dy_local;
        m_currentPose.x += del_x;
        m_currentPose.y += del_y;
        // report as a field heading (0 = +y, 90 deg = +x, CW positive)
        m_currentPose.theta = mathToHeading(theta_rad + m_headingOffset);
        m_lastRawTheta = theta_rad;
        // ! m_mutex.give();

        m_prevTheta = theta_rad;

        // wheelResult.error is NONE when the tracking wheels aren't the source
        m_lastOdomError = m_usingEncoderHeading ? OdomError::IMU_FALLBACK : wheelResult.error;
    }

    Pose Odometry::getPose() {
        // ! m_mutex.take();
        Pose pose = m_currentPose;
        // ! m_mutex.give();
        return pose;
    }

    void Odometry::setPose(Pose pose) {
        // ! m_mutex.take();
        m_currentPose.x = pose.x;
        m_currentPose.y = pose.y;
        m_currentPose.theta = utils::wrapAngle(pose.theta);
        // offset is kept in the math frame: math angle = raw + offset
        m_headingOffset =
            utils::wrapAngle(headingToMath(pose.theta) - m_lastRawTheta);
        // !m_mutex.give();
    }

    Position Odometry::getPosition() {
        m_mutex.take();
        Position pos = {m_currentPose.x, m_currentPose.y};
        m_mutex.give();
        return pos;
    }

    double Odometry::getPosX() {
        m_mutex.take();
        double x = m_currentPose.x;
        m_mutex.give();
        return x;
    }

    double Odometry::getPosY() {
        m_mutex.take();
        double y = m_currentPose.y;
        m_mutex.give();
        return y;
    }

    OdomError Odometry::getOdomError() { return m_lastOdomError.load(); }

    OdomError Odometry::getTrackingWheelError() {
        return m_lastWheelError.load();
    }

    YawResult Odometry::getYaw(void) {
        // Read the IMU directly so the heading is fresher than the last
        // updatePose()
        if (!m_usingEncoderHeading) {
            YawResult imuResult = getIMUYaw();
            if (imuResult.error != OdomError::NONE) {
                return imuResult;
            }

            m_mutex.take();
            const double offset = m_headingOffset;
            m_mutex.give();

            // raw yaw + offset is the math angle, convert it to a field heading
            // like Pose::theta
            return {mathToHeading(imuResult.yaw + offset), OdomError::NONE};
        }

        // updatePose() is on encoder heading (IMU down, or just back and not
        // rebased yet)
        m_mutex.take();
        const double heading = mathToHeading(m_lastRawTheta + m_headingOffset);
        m_mutex.give();

        return {heading, OdomError::NONE};
    }

    YawResult Odometry::getIMUYaw(void) {

        // imu disconnected
        if (!imu.is_installed()) {
            return {0.0, OdomError::IMU_DISCONNECTED};
        }

        // imu still calibrating
        if (imu.is_calibrating()) {
            return {0.0, OdomError::IMU_CALIBRATING};
        }

        pros::quaternion_s_t qt = imu.get_quaternion();

        // If encounter IMU failure, and retry
        if (std::isnan(qt.w) || qt.w == PROS_ERR_F) {
            qt = imu.get_quaternion();
            // pros comm error
            if (std::isnan(qt.w) || qt.w == PROS_ERR_F)
                return {0.0, OdomError::IMU_COMMUNICATION_ERROR};
        }

        // yaw formula = atan2(2(wz + xy), 1 - 2(y^2 + z^2))
        double yaw_rad = std::atan2(2 * ((qt.w * qt.z) + (qt.x * qt.y)),
                                    1 - (2 * ((qt.y * qt.y) + (qt.z * qt.z))));

        // angle is returned from -pi to pi
        return {-yaw_rad, OdomError::NONE};
    }

    WheelTravelResult Odometry::getOdomWheelTravel(const OdomInputs &inputs) {
        WheelTravelResult result = {{0, 0}, OdomError::NONE};

        // check for error on both wheels
        if (!inputs.parValid && !inputs.perpValid) {
            result.error = OdomError::TRACKING_WHEEL_ERROR;
            return result;
        }

        // get parallel value if valid
        if (inputs.parValid) {
            result.travel.parallel = inputs.dsPar;
        } else {
            result.error = OdomError::PARALLEL_WHEEL_ERROR;
            return result;
        }

        // get perpendicular value if valid
        if (inputs.perpValid) {
            result.travel.perpendicular = inputs.dsPerp;
        } else {
            result.error = OdomError::PERPENDICULAR_WHEEL_ERROR;
            return result;
        }

        return result;
    }

    VelocityResult Odometry::getParallelVel(const OdomInputs &inputs) {
        if (inputs.dt <= 0.0) {
            return {0.0, OdomError::MOTOR_ENCODER_ERROR};
        }

        // return the wheel velocity if valid
        if (!m_config.useMotorEncoders && inputs.parValid) {
            return {inputs.dsPar / inputs.dt, OdomError::NONE};
        }

        // fallback to the drive encoders
        if (inputs.imeValid) {
            double forwardDistance = (inputs.dsLeft + inputs.dsRight) / 2.0;
            return {forwardDistance / inputs.dt, OdomError::NONE};
        }

        return {0.0, OdomError::MOTOR_ENCODER_ERROR};
    }

    DriveTravelResult Odometry::getDriveEncoderTravel(
        const OdomInputs &inputs) {
        if (!inputs.imeValid) {
            return {0.0, 0.0, OdomError::MOTOR_ENCODER_ERROR};
        }

        return {inputs.dsLeft, inputs.dsRight, OdomError::NONE};
    }

    double Odometry::averageMotorGroupVelocities(
        const pros::MotorGroup &group) {
        std::vector<double> velocities = group.get_actual_velocity_all();
        if (velocities.empty()) {
            return PROS_ERR_F;
        }

        double sum = 0.0;
        size_t validCount = 0;

        for (auto vel : velocities) {
            // Skip invalid motor readings, same as the position averaging
            if (vel == PROS_ERR_F || !std::isfinite(vel)) {
                continue;
            }
            sum += vel;
            validCount++;
        }

        // No usable motors
        if (validCount == 0) {
            return PROS_ERR_F;
        }

        return sum / static_cast<double>(validCount);
    }

    void Odometry::startTask() {
        m_taskMutex.take();

        bool running = false;
        if (m_taskHandle != nullptr) {
            const auto state = pros::c::task_get_state(m_taskHandle);
            running = state != pros::E_TASK_STATE_DELETED &&
                      state != pros::E_TASK_STATE_INVALID;
        }

        if (!running) {
            m_taskHandle = pros::Task::create(
                Odometry::odomTask, TASK_PRIORITY_DEFAULT + 1,
                TASK_STACK_DEPTH_DEFAULT, "Odom Task");
        }

        m_taskMutex.give();
    }

    // Background odom loop, started through startTask(). Runs every 10 ms,
    // independent of PathFollower::step(), so pose stays current in every mode.
    void Odometry::odomTask() {
        using Clock = std::chrono::steady_clock;
        constexpr auto PERIOD = std::chrono::milliseconds(10);
        auto nextUpdate = Clock::now();

        while (true) {
            odom.updatePose();
            nextUpdate += PERIOD;
            std::this_thread::sleep_until(nextUpdate);
        }
    }

    // ! TAI: move this to the new tuning file
    void Odometry::calculateTrackingWheelOffsets() {

        // Calibration settings
        const int TURN_SPEED = 120;
        const double TARGET_ROTATION = 4.0 * std::numbers::pi;

        // Variables for calibration timeout
        using Clock = std::chrono::steady_clock;
        constexpr auto CALIBRATION_STEP = std::chrono::milliseconds(10);
        constexpr auto TIMEOUT =
            std::chrono::seconds(30); // 30 seconds total for both spins
        const auto calibrationStart = Clock::now();

        // Variables for running sums
        double sumParallelTheta = 0.0;
        double sumPerpendicularTheta = 0.0;
        double sumThetaSquared = 0.0;

        for (int direction : {1, -1}) {

            // Record starting tracking wheel positions
            double startParallel = parallelTrackingWheel.get_position();
            double startPerpendicular =
                perpendicularTrackingWheel.get_position();

            // Check for tracking wheel sensor errors
            if (startParallel == PROS_ERR || startPerpendicular == PROS_ERR) {
                // pros::lcd::print(0, "Calibration: Tracking wheel error!");
                return;
            }

            // Set up IMU rotation tracking
            YawResult initialYaw = getIMUYaw();

            if (initialYaw.error != OdomError::NONE) {
                // pros::lcd::print(0, "Calibration: IMU error!");
                return;
            }

            double previousYaw = initialYaw.yaw;
            double totalRotation = 0.0;

            leftMotors.move_velocity(TURN_SPEED * direction);
            rightMotors.move_velocity(-TURN_SPEED * direction);

            while (std::abs(totalRotation) < TARGET_ROTATION) {

                // Stop calibration if the time limit is exceeded
                if (Clock::now() - calibrationStart >= TIMEOUT) {
                    leftMotors.move_velocity(0);
                    rightMotors.move_velocity(0);
                    // pros::lcd::print(0, "Calibration timeout!");
                    return;
                }

                YawResult result = getIMUYaw();

                if (result.error != OdomError::NONE) {
                    leftMotors.move_velocity(0);
                    rightMotors.move_velocity(0);
                    return;
                }

                double currentYaw = result.yaw;

                double deltaYaw = angleDiffRad(currentYaw, previousYaw);

                totalRotation += deltaYaw;
                previousYaw = currentYaw;

                std::this_thread::sleep_for(CALIBRATION_STEP);
            }

            // Stop the robot
            leftMotors.move_velocity(0);
            rightMotors.move_velocity(0);

            // Allow robot to settle before calculation
            std::this_thread::sleep_for(std::chrono::milliseconds(500));

            // Account for any additional rotation while settling
            YawResult finalYaw = getIMUYaw();

            if (finalYaw.error != OdomError::NONE) {
                // pros::lcd::print(0, "Calibration: IMU error!");
                return;
            }

            double finalDeltaYaw = angleDiffRad(finalYaw.yaw, previousYaw);

            totalRotation += finalDeltaYaw;

            // Get final tracking wheel positions
            double endParallel = parallelTrackingWheel.get_position();
            double endPerpendicular = perpendicularTrackingWheel.get_position();

            if (endParallel == PROS_ERR || endPerpendicular == PROS_ERR) {
                // pros::lcd::print(0, "Calibration: Tracking wheel error!");
                return;
            }

            // Calculate change in sensor positions
            double parallelDelta = endParallel - startParallel;
            double perpendicularDelta = endPerpendicular - startPerpendicular;

            // Convert sensor positions to inches
            double parallelDistance = (parallelDelta / 36000.0) *
                                      std::numbers::pi *
                                      m_config.parallelWheelDiameter;
            double perpendicularDistance = (perpendicularDelta / 36000.0) *
                                           std::numbers::pi *
                                           m_config.perpendicularWheelDiameter;

            // Prevent division by invalid/near-zero rotation
            if (!std::isfinite(totalRotation) ||
                std::abs(totalRotation) < 1e-6 ||
                !std::isfinite(parallelDistance) ||
                !std::isfinite(perpendicularDistance)) {
                // pros::lcd::print(0, "Calibration: Invalid Measurements");
                return;
            }

            // Add measurements from both spin directions
            sumParallelTheta += parallelDistance * totalRotation;
            sumPerpendicularTheta += perpendicularDistance * totalRotation;
            sumThetaSquared += totalRotation * totalRotation;
        }

        // Validate accumulated measurements before calculating offsets
        if (!std::isfinite(sumThetaSquared) || sumThetaSquared < 1e-9 ||
            !std::isfinite(sumParallelTheta) ||
            !std::isfinite(sumPerpendicularTheta)) {
            // pros::lcd::print(0, "Calibration: Invalid Measurements");
            return;
        }

        // Calculate signed tracking wheel offsets
        double parallelOffset = sumParallelTheta / sumThetaSquared;
        double perpendicularOffset = -sumPerpendicularTheta / sumThetaSquared;

        // Display calculated tracking wheel offsets (testing)
        // pros::lcd::print(0, "Parallel Offset: %.3f in", parallelOffset);
        // pros::lcd::print(1, "Perpendicular Offset: %.3f in",
        // perpendicularOffset);
    }

    Odometry odom({PARALLEL_TRACKING_WHEEL_DIAMETER,
                   PERPENDICULAR_TRACKING_WHEEL_DIAMETER,
                   PARALLEL_TRACKING_WHEEL_OFFSET,
                   PERPENDICULAR_TRACKING_WHEEL_OFFSET, false,
                   DRIVE_WHEEL_DIAMETER_INCHES, TRACK_WIDTH});
