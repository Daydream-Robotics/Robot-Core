#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "localization/ekf/se2.hpp"
#include "localization/pose.hpp"

// one cycle of odometry increments, defined by the odometry input adapter
struct OdomInputs;

/**
 * @brief Velocity estimate, for logging and comparing against the brain's omegaRadS. Not used by FullEkf or the MPC.
 */
struct Twist {
    int64_t tUs = 0; ///< Nano steady_clock time (us)
    double v = 0.0; ///< forward speed (in/s)
    double omega = 0.0; ///< turn rate (rad/s), clockwise positive like Pose::theta (the MPC's w is counterclockwise positive)
    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero(); ///< covariance of (v, omega), in²/s² and rad²/s²
};

/**
 * @brief Gate rejections and health flags, for logging and health checks.
 */
struct OdomHealth {
    uint32_t rejectedPar = 0; ///< parallel wheel rows rejected, since startup
    uint32_t rejectedPerp = 0; ///< perpendicular wheel rows rejected, since startup
    uint32_t rejectedIme = 0; ///< IME rows rejected, both sides, since startup
    uint32_t rejectedImu = 0; ///< IMU rows rejected, since startup
    uint32_t offeredPar = 0;  ///< parallel wheel rows that reached the gate, since startup
    uint32_t offeredPerp = 0; ///< perpendicular wheel rows that reached the gate, since startup
    uint32_t offeredIme = 0; ///< IME rows that reached the gate, both sides, since startup
    uint32_t offeredImu = 0; ///< IMU rows that reached the gate, since startup
    bool slipThisCycle = false; ///< both IMEs rejected while the parallel wheel was kept
    bool predictOnly = false; ///< no row was applied this cycle
};

/**
 * @brief Odometry EKF: fuses tracking wheels, IMEs, and IMU. Takes relative movements.
 *
 * State is (x, y, theta, v_x, v_y, omega). Pose is in the odometry frame, and v_x, v_y are
 * sideways and forward speed in the robot frame (along +X and +Y at heading 0).
 *
 * Thread safety: step() and reset() run on one thread (EkfLoop's EKF thread). The getters and
 * increment() may be called from any thread. Register callbacks before the first step().
 */
class OdomEkf {
public:
    using State = Eigen::Matrix<double, 6, 1>; ///< x, y, theta, v_x, v_y, omega
    using Cov = Eigen::Matrix<double, 6, 6>;

    /**
     * @brief Constructs the filter at the origin with zero velocity.
     */
    OdomEkf() = default;

    /**
     * @brief Runs one predict + update cycle.
     *
     * @param in This cycle's increments and which sources are valid.
     */
    void step(const OdomInputs& in);

    /**
     * @brief Latest state.
     *
     * @return State (x, y, theta, v_x, v_y, omega), a copy.
     */
    State state() const;

    /**
     * @brief Latest state covariance.
     *
     * @return Cov 6x6 covariance, same order as the state, a copy.
     */
    Cov covariance() const;

    /**
     * @brief Resets the pose and zeroes the velocity. The odometry-frame origin is arbitrary.
     *
     * @param pose New pose in the odometry frame.
     */
    void reset(const Pose& pose);

    /**
     * @brief Sets the whole state, covariance and time, for starting a replay segment from a logged step.
     *
     * Clears the increment history so increment() doesn't span the jump. Doesn't call any subscriber.
     * Ignored if the state or covariance has a NaN or infinity.
     *
     * @param state State (x, y, theta, v_x, v_y, omega) from odom.csv.
     * @param cov 6x6 covariance from odom.csv.
     * @param tUs Time of that step (us), the next step()'s dt is measured from it.
     * @param accelY |forward acceleration| over that step (in/s^2), for the next step's IME noise.
     */
    void restore(const State& state, const Cov& cov, int64_t tUs, double accelY);

    using PoseCallback = std::function<void(const StampedPose&)>;
    using IncrementCallback = std::function<void(const PoseIncrement&)>;

    // Callbacks run on the step() thread, after the lock is released. They may call the const
    // getters and increment(), but must not call step(), reset(), onPose(), or onIncrement().

    /**
     * @brief Subscribes to the odometry-frame pose, called after every step (100 Hz).
     *
     * Feeds the LiDAR pose buffer. Every subscriber gets every sample, not only the latest.
     *
     * @param cb Called with the pose, its time, and the pose block of P.
     */
    void onPose(PoseCallback cb);

    /**
     * @brief Subscribes to the per-cycle increment, called after every step.
     *
     * The full EKF's prediction input.
     *
     * @param cb Called with this cycle's motion in the previous pose's frame and its covariance.
     */
    void onIncrement(IncrementCallback cb);

    /**
     * @brief Motion between two times, composed from the per-cycle increments (for KISS-ICP).
     *
     * Treats cycles as independent when combining covariance, which is an approximation.
     * Uses whole cycles and truncates at any gap where consecutive increments are not contiguous,
     * so the returned t0Us, t1Us are the contiguous span actually covered.
     *
     * @param t0Us Start time, Nano steady_clock (us).
     * @param t1Us End time, Nano steady_clock (us).
     * @return std::optional<PoseIncrement> Nothing if t0Us is older than the buffer (or before a
     * reset()), or newer than the latest step.
     */
    std::optional<PoseIncrement> increment(int64_t t0Us, int64_t t1Us) const;

    /**
     * @brief Latest forward speed and turn rate.
     *
     * @return Twist v_y and omega from the state, with their 2x2 block of P.
     */
    Twist twist() const;

    /**
     * @brief Rejection counts and this cycle's health flags.
     *
     * @return OdomHealth A copy.
     */
    OdomHealth health() const;

private:
    static constexpr int MAX_ROWS = 5; ///< parallel, perpendicular, two IMEs, IMU

    using MeasVec = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, MAX_ROWS, 1>; ///< up to MAX_ROWS x 1
    using MeasMat = Eigen::Matrix<double, Eigen::Dynamic, 6, 0, MAX_ROWS, 6>; ///< up to MAX_ROWS x 6
    using MeasCov = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, MAX_ROWS, MAX_ROWS>; ///< up to MAX_ROWS x MAX_ROWS
    using Gain = Eigen::Matrix<double, 6, Eigen::Dynamic, 0, 6, MAX_ROWS>; ///< 6 x up to MAX_ROWS

    /**
     * @brief Stacked measurement for one cycle: only the rows for valid sources.
     */
    struct Measurement {
        MeasVec z; ///< measured increments, one row per valid source
        MeasMat H; ///< maps the state to each row
        MeasCov R; ///< measurement noise, diagonal
        enum Source : uint8_t { PAR, PERP, IME_L, IME_R, IMU }; ///< sensor a row came from
        std::array<Source, MAX_ROWS> src{}; ///< which sensor each row came from
    };

    /**
     * @brief Moves the state forward by dt with constant velocities and grows P by the process noise.
     *
     * @param dt Seconds since the last step.
     */
    void predict(double dt);

    /**
     * @brief Builds z, H, and R from the valid sources in this cycle's inputs.
     *
     * @param in This cycle's increments.
     * @return Measurement The stacked rows. Empty if no source is valid.
     */
    Measurement buildMeasurement(const OdomInputs& in) const;

    /**
     * @brief Corrects the state with one stacked measurement (Joseph-form covariance update).
     *
     * @param m Measurement from buildMeasurement().
     */
    void update(const Measurement& m);

    /**
     * @brief Counts one gated row against its source: always offered, rejected if it failed the gate.
     *
     * @param src Sensor the row came from.
     * @param kept True if the row passed the gate.
     */
    void countRow(Measurement::Source src, bool kept);

    /**
     * @brief This cycle's increment, from the pose before predict() to the pose after update().
     *
     * @param before State at the start of the step.
     * @param t0Us Start of the step, Nano steady_clock (us).
     * @return PoseIncrement Motion in before's frame, with this step's covariance only.
     */
    PoseIncrement stepIncrement(const State& before, int64_t t0Us) const;

    /**
     * @brief Sends the pose and the increment to every subscriber. Caller does not hold m_mutex.
     *
     * Copies the subscriber lists under m_mutex and calls them after releasing it, so onPose() and
     * onIncrement() are safe from another thread while the EKF runs.
     *
     * @param pose This cycle's odometry-frame pose.
     * @param inc This cycle's increment from stepIncrement().
     */
    void publish(const StampedPose& pose, const PoseIncrement& inc);

    /**
     * @brief Stores this cycle's increment in the ring buffer. Caller holds m_mutex.
     *
     * @param inc This cycle's increment from stepIncrement().
     */
    void storeIncrement(const PoseIncrement& inc);

    static constexpr int INCREMENT_HISTORY = 100; ///< increments kept for increment(t0, t1), 1 s at 100 Hz

    /**
     * @brief Covariance at startup, after reset(), and for the velocities after a link stall.
     *
     * Pose variances are tiny because the odometry frame starts where the filter starts.
     * Velocity std devs are the robot's top speeds (60 in/s, 4 rad/s), because the robot may be
     * moving at full speed when reset() runs on a link reconnect.
     */
    static inline const Cov initialP = (State() << 1e-4, 1e-4, 1e-6, 3600.0, 3600.0, 16.0).finished().asDiagonal().toDenseMatrix();

    mutable std::mutex m_mutex; ///< guards the state, covariances, time, and increment buffer

    State m_s = State::Zero(); ///< starts at the odometry-frame origin, at rest
    Cov m_P = initialP; ///< same start as reset()
    Cov m_Pstep = Cov::Zero(); ///< covariance of this cycle's motion only, pose part starts at zero each step

    int64_t m_tUs = 0; ///< time of the latest step, Nano steady_clock (us)

    std::vector<PoseCallback> m_poseCallbacks; ///< onPose() subscribers, guarded by m_mutex
    std::vector<IncrementCallback> m_incrementCallbacks; ///< onIncrement() subscribers, guarded by m_mutex

    std::array<PoseIncrement, INCREMENT_HISTORY> m_increments{}; ///< ring buffer, oldest overwritten first
    int m_incrementHead = 0; ///< index the next increment is written to
    int m_incrementCount = 0; ///< how many of m_increments are filled

    OdomHealth m_health; ///< returned by health()
    double m_prevVy = 0.0; ///< v_y at the end of the previous step (in/s)
    double m_accelY = 0.0; ///< |forward acceleration| over the previous step (in/s^2), used in the IME noise
    bool m_omegaObserved = true; ///< whether an accepted row that depends on omega was applied in the last step
};
