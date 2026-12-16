#include "localization/ekf/log/ekfLogReader.hpp"

#include <cstdlib>
#include <fstream>
#include <iterator>
#include <sstream>
#include <type_traits>

#include "config/constants/ekfConstants.hpp"

namespace {

/**
 * @brief Splits text at every separator, keeping empty parts.
 *
 * @param text Text to split.
 * @param separator ',' between columns, ';' inside a list column.
 * @return std::vector<std::string> The parts, empty for empty text.
 */
std::vector<std::string> splitString(const std::string& text, char separator) {
    // if the text is empty return no parts
    if (text.empty()) {
        return {};
    }

    std::stringstream stream(text);
    std::string part;
    std::vector<std::string> parts;

    // each part between separators
    while (std::getline(stream, part, separator)) {
        parts.push_back(part);
    }

    // if the text ends with the separator add the empty last part getline skips
    if (text.back() == separator) {
        parts.push_back("");
    }

    return parts;
}

/**
 * @brief Reads a whole column as an integer.
 *
 * @param text Column text.
 * @return std::optional<int64_t> The value, nothing if the text is empty or not all of it is a number.
 */
std::optional<int64_t> intValue(const std::string& text) {
    // if the text is empty return nothing
    if (text.empty()) {
        return std::nullopt;
    }

    char* end = nullptr;
    const long long value = std::strtoll(text.c_str(), &end, 10);

    // if any character wasn't part of the number return nothing
    if (end != text.c_str() + text.size()) {
        return std::nullopt;
    }

    return static_cast<int64_t>(value);
}

/**
 * @brief Reads a whole column as a double, exact for values written with exactString().
 *
 * @param text Column text.
 * @return std::optional<double> The value, nothing if the text is empty or not all of it is a number.
 */
std::optional<double> doubleValue(const std::string& text) {
    // if the text is empty return nothing
    if (text.empty()) {
        return std::nullopt;
    }

    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);

    // if any character wasn't part of the number return nothing
    if (end != text.c_str() + text.size()) {
        return std::nullopt;
    }

    return value;
}

/**
 * @brief Reads a column written by boolString().
 *
 * @param text Column text.
 * @return std::optional<bool> true for "1", false for "0", nothing otherwise.
 */
std::optional<bool> boolValue(const std::string& text) {
    // "1" is true, "0" is false anything else returns nothing
    if (text == "1") {
        return true;
    }
    else if (text == "0") {
        return false;
    }
    return std::nullopt;
}

/**
 * @brief Reads a list column written by joinedString().
 *
 * @tparam T Element type, floats read with doubleValue() and integers with intValue().
 * @param text Column text, values joined with ';'.
 * @return std::optional<std::vector<T>> The values, empty for an empty column, nothing if one doesn't parse.
 */
template<class T>
std::optional<std::vector<T>> listValue(const std::string& text) {
    std::vector<T> values;

    // each value in the column, joined with ';'
    for (const std::string& part : splitString(text, ';')) {
        // parse as a double for floating types, otherwise as an integer
        if constexpr (std::is_floating_point_v<T>) {
            const std::optional<double> v = doubleValue(part);

            // if a value doesn't parse return nothing
            if (!v) {
                return std::nullopt;
            }
            values.push_back(static_cast<T>(*v));
        }
        else {
            const std::optional<int64_t> v = intValue(part);

            // if a value doesn't parse return nothing
            if (!v) {
                return std::nullopt;
            }
            values.push_back(static_cast<T>(*v));
        }
    }

    return values;
}

/**
 * @brief Reads a matrix written row by row, starting at one column.
 *
 * @tparam Matrix Fixed-size Eigen matrix.
 * @param row Columns of one row.
 * @param first Column of the (0, 0) entry.
 * @return std::optional<Matrix> The matrix, nothing if an entry doesn't parse.
 */
template<class Matrix>
std::optional<Matrix> matrixValue(const std::vector<std::string>& row, std::size_t first) {
    Matrix out = Matrix::Zero();

    // entries row by row starting at column first
    for (Eigen::Index r = 0; r < out.rows(); ++r) {
        for (Eigen::Index c = 0; c < out.cols(); ++c) {
            const std::optional<double> v = doubleValue(row[first + static_cast<std::size_t>(r * out.cols() + c)]);

            // if an entry doesn't parse return nothing
            if (!v) {
                return std::nullopt;
            }
            out(r, c) = *v;
        }
    }

    return out;
}

/**
 * @brief A header an older log wrote for one stream, read as if it were the current one.
 */
struct OlderHeader {
    EkfLogStream stream;  ///< Stream the header belongs to.
    const char* header;   ///< Header row the older log wrote.
};

/**
 * @brief Where a column comes from when an older header doesn't have it: another older column, or fixed text.
 */
struct ColumnDefault {
    EkfLogStream stream;            ///< Stream the column belongs to.
    const char* column;             ///< Column name in ekfLogHeader(stream).
    const char* value;              ///< Text the column reads as if copyFrom is null or not in the older header.
    const char* copyFrom = nullptr; ///< Older column to copy instead, e.g. a column that was split in two.
};

/**
 * @brief Older headers readRows() accepts. Each column one of them doesn't have needs a ColumnDefault.
 */
const OlderHeader kOlderHeaders[] = {
    // sample.csv before positionDeg and tuningId, 18 columns
    {EkfLogStream::SAMPLE,
     "tNanoUs,stateSeq,imeRad,wheelRad,imeStepRad,wheelStepRad,positionsKnown,positionEpoch,omegaRadS,"
     "groupFlags,wheelFlags,status,lastRequestId,lastError,batteryMv,ctrlAxes,ctrlButtons,rxErrors"},
    // sample.csv with positionDeg, before tuningId, 19 columns
    {EkfLogStream::SAMPLE,
     "tNanoUs,stateSeq,imeRad,wheelRad,imeStepRad,wheelStepRad,positionDeg,positionsKnown,positionEpoch,omegaRadS,"
     "groupFlags,wheelFlags,status,lastRequestId,lastError,batteryMv,ctrlAxes,ctrlButtons,rxErrors"},
    // inputs.csv before separate imeLeftValid/imeRightValid, 11 columns
    {EkfLogStream::INPUTS,
     "tUs,dt,dsPar,dsPerp,dsLeft,dsRight,dTheta,parValid,perpValid,imeValid,imuValid"},
};

/**
 * @brief Values for columns an older header doesn't have.
 */
const ColumnDefault kColumnDefaults[] = {
    {EkfLogStream::SAMPLE, "positionDeg", ""},
    {EkfLogStream::SAMPLE, "tuningId", "0"},
    // older logs had one imeValid for both sides
    {EkfLogStream::INPUTS, "imeLeftValid", "0", "imeValid"},
    {EkfLogStream::INPUTS, "imeRightValid", "0", "imeValid"},
};

/**
 * @brief Where one current column comes from when reading an older header.
 */
struct ColumnSource {
    std::optional<std::size_t> olderIndex;  ///< Column index in the older row, nothing if the older header doesn't have it.
    std::string value;                      ///< Text the column reads as if olderIndex is nothing.
};

/**
 * @brief Finds where each current column comes from in an older header.
 *
 * @param stream Stream the header belongs to.
 * @param header Header row read from the file.
 * @return std::optional<std::vector<ColumnSource>> One entry per ekfLogHeader(stream) column, nothing if the header
 * isn't in kOlderHeaders or a column it doesn't have has no ColumnDefault.
 */
std::optional<std::vector<ColumnSource>> olderColumns(EkfLogStream stream, const std::string& header) {
    // each older header
    for (const OlderHeader& older : kOlderHeaders) {
        // if this entry is for another stream or a different header skip it
        if (older.stream != stream || header != older.header) {
            continue;
        }

        const std::vector<std::string> olderNames = splitString(older.header, ',');
        std::vector<ColumnSource> sources;

        // each current column
        for (const std::string& name : splitString(ekfLogHeader(stream), ',')) {
            ColumnSource source;

            // if the older header has this column take it from there
            for (std::size_t i = 0; i < olderNames.size() && !source.olderIndex; ++i) {
                if (olderNames[i] == name) {
                    source.olderIndex = i;
                }
            }

            // if the older header doesn't have it look for its default, copying the named older column if there is one
            bool hasDefault = false;
            for (const ColumnDefault& fallback : kColumnDefaults) {
                if (!source.olderIndex && !hasDefault && fallback.stream == stream && name == fallback.column) {
                    source.value = fallback.value;
                    hasDefault = true;
                    for (std::size_t i = 0; fallback.copyFrom != nullptr && i < olderNames.size(); ++i) {
                        if (olderNames[i] == fallback.copyFrom) {
                            source.olderIndex = i;
                        }
                    }
                }
            }

            // if it's in neither return nothing
            if (!source.olderIndex && !hasDefault) {
                return std::nullopt;
            }
            sources.push_back(std::move(source));
        }

        return sources;
    }

    return std::nullopt;
}

/**
 * @brief Reads one stream's file, checks its header, and splits every row into columns.
 *
 * @param dir Run folder.
 * @param stream Stream to read.
 * @param required If false, a missing file reads as no rows.
 * @return std::optional<std::vector<std::vector<std::string>>> The rows in ekfLogHeader(stream) column order, nothing
 * if a required file is missing, the header is neither ekfLogHeader(stream) nor one in kOlderHeaders, or a row has a
 * different column count than the header.
 */
std::optional<std::vector<std::vector<std::string>>> readRows(const std::string& dir, EkfLogStream stream, bool required) {
    using Rows = std::vector<std::vector<std::string>>;

    const std::string path = dir + "/" + ekfLogFileName(stream);
    std::ifstream file(path);

    // if the file didn't open return nothing if it's required, otherwise no rows
    if (!file.is_open()) {
        if (required) {
            return std::nullopt;
        }
        return Rows{};
    }

    // if there's no first line return nothing
    std::string header;
    if (!std::getline(file, header)) {
        return std::nullopt;
    }

    // if the header is an older one map its columns to the current ones
    std::optional<std::vector<ColumnSource>> sources;
    if (header != ekfLogHeader(stream)) {
        sources = olderColumns(stream, header);

        // if it isn't a known older header either return nothing
        if (!sources) {
            return std::nullopt;
        }
    }

    // column count from the header
    const std::size_t columns = splitString(header, ',').size();

    // each row split into columns skipping empty lines
    Rows rows;
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty()) {
            continue;
        }

        std::vector<std::string> row = splitString(line, ',');

        // if a row has a different column count than the header return nothing
        if (row.size() != columns) {
            return std::nullopt;
        }

        // if the header is an older one rebuild the row in the current column order
        if (sources) {
            std::vector<std::string> current;
            current.reserve(sources->size());
            for (const ColumnSource& source : *sources) {
                // if the older row has the column copy it, otherwise use its default
                if (source.olderIndex) {
                    current.push_back(row[*source.olderIndex]);
                }
                else {
                    current.push_back(source.value);
                }
            }
            row = std::move(current);
        }

        rows.push_back(std::move(row));
    }

    return rows;
}

/**
 * @brief Reads a sample.csv row.
 *
 * @param row Columns, in ekfLogHeader(EkfLogStream::SAMPLE) order.
 * @return std::optional<SerialLink::Sample> The sample, nothing if a column doesn't parse.
 */
std::optional<SerialLink::Sample> sampleRecord(const std::vector<std::string>& row) {
    // every Sample field in declaration order, each list column joined with ';'
    const std::optional<int64_t> tNanoUs = intValue(row[0]);
    const std::optional<int64_t> stateSeq = intValue(row[1]);
    const std::optional<std::vector<double>> imeRad = listValue<double>(row[2]);
    const std::optional<std::vector<double>> wheelRad = listValue<double>(row[3]);
    const std::optional<std::vector<double>> imeStepRad = listValue<double>(row[4]);
    const std::optional<std::vector<double>> wheelStepRad = listValue<double>(row[5]);
    const std::optional<std::vector<double>> positionDeg = listValue<double>(row[6]);
    const std::optional<bool> positionsKnown = boolValue(row[7]);
    const std::optional<int64_t> positionEpoch = intValue(row[8]);
    const std::optional<std::vector<float>> omegaRadS = listValue<float>(row[9]);
    const std::optional<std::vector<uint8_t>> groupFlags = listValue<uint8_t>(row[10]);
    const std::optional<std::vector<uint8_t>> wheelFlags = listValue<uint8_t>(row[11]);
    const std::optional<int64_t> status = intValue(row[12]);
    const std::optional<int64_t> lastRequestId = intValue(row[13]);
    const std::optional<int64_t> lastError = intValue(row[14]);
    const std::optional<int64_t> batteryMv = intValue(row[15]);
    const std::optional<std::vector<int8_t>> ctrlAxes = listValue<int8_t>(row[16]);
    const std::optional<int64_t> ctrlButtons = intValue(row[17]);
    const std::optional<int64_t> rxErrors = intValue(row[18]);
    const std::optional<int64_t> tuningId = intValue(row[19]);

    // if a column doesn't parse return nothing
    if (!tNanoUs || !stateSeq || !imeRad || !wheelRad || !imeStepRad || !wheelStepRad || !positionDeg ||
        !positionsKnown || !positionEpoch || !omegaRadS || !groupFlags || !wheelFlags || !status ||
        !lastRequestId || !lastError || !batteryMv || !ctrlAxes || !ctrlButtons || !rxErrors || !tuningId) {
        return std::nullopt;
    }

    SerialLink::Sample sample;

    // if ctrlAxes doesn't have one value per axis return nothing
    if (ctrlAxes->size() != std::size(sample.ctrlAxes)) {
        return std::nullopt;
    }

    sample.tNanoUs = *tNanoUs;
    sample.stateSeq = static_cast<uint16_t>(*stateSeq);
    sample.imeRad = *imeRad;
    sample.wheelRad = *wheelRad;
    sample.imeStepRad = *imeStepRad;
    sample.wheelStepRad = *wheelStepRad;
    sample.positionDeg = *positionDeg;
    sample.positionsKnown = *positionsKnown;
    sample.positionEpoch = static_cast<uint32_t>(*positionEpoch);
    sample.omegaRadS = *omegaRadS;
    sample.groupFlags = *groupFlags;
    sample.wheelFlags = *wheelFlags;
    sample.status = static_cast<uint8_t>(*status);
    sample.lastRequestId = static_cast<uint8_t>(*lastRequestId);
    sample.lastError = static_cast<uint8_t>(*lastError);
    sample.batteryMv = static_cast<uint16_t>(*batteryMv);

    // copy each controller axis into the array
    for (std::size_t i = 0; i < std::size(sample.ctrlAxes); ++i) {
        sample.ctrlAxes[i] = (*ctrlAxes)[i];
    }

    sample.ctrlButtons = static_cast<uint16_t>(*ctrlButtons);
    sample.rxErrors = static_cast<uint16_t>(*rxErrors);
    sample.tuningId = static_cast<uint8_t>(*tuningId);

    return sample;
}

/**
 * @brief Reads a heading.csv row.
 *
 * @param row Columns t0Us, t1Us, valid, dTheta.
 * @return std::optional<HeadingRecord> The record, nothing if a column doesn't parse.
 */
std::optional<HeadingRecord> headingRecord(const std::vector<std::string>& row) {
    // t0Us, t1Us, valid, dTheta
    const std::optional<int64_t> t0Us = intValue(row[0]);
    const std::optional<int64_t> t1Us = intValue(row[1]);
    const std::optional<bool> valid = boolValue(row[2]);
    const std::optional<double> dTheta = doubleValue(row[3]);

    // if a column doesn't parse return nothing
    if (!t0Us || !t1Us || !valid || !dTheta) {
        return std::nullopt;
    }

    HeadingRecord record;
    record.t0Us = *t0Us;
    record.t1Us = *t1Us;

    // if the IMU answered keep its heading change
    if (*valid) {
        record.dTheta = *dTheta;
    }

    return record;
}

/**
 * @brief Reads an inputs.csv row.
 *
 * @param row Columns, in ekfLogHeader(EkfLogStream::INPUTS) order.
 * @return std::optional<OdomInputs> The inputs, nothing if a column doesn't parse.
 */
std::optional<OdomInputs> inputsRecord(const std::vector<std::string>& row) {
    // time, then the travel and heading change, then the valid flags
    const std::optional<int64_t> tUs = intValue(row[0]);
    const std::optional<double> dt = doubleValue(row[1]);
    const std::optional<double> dsPar = doubleValue(row[2]);
    const std::optional<double> dsPerp = doubleValue(row[3]);
    const std::optional<double> dsLeft = doubleValue(row[4]);
    const std::optional<double> dsRight = doubleValue(row[5]);
    const std::optional<double> dTheta = doubleValue(row[6]);
    const std::optional<bool> parValid = boolValue(row[7]);
    const std::optional<bool> perpValid = boolValue(row[8]);
    const std::optional<bool> imeLeftValid = boolValue(row[9]);
    const std::optional<bool> imeRightValid = boolValue(row[10]);
    const std::optional<bool> imuValid = boolValue(row[11]);

    // if a column doesn't parse return nothing
    if (!tUs || !dt || !dsPar || !dsPerp || !dsLeft || !dsRight || !dTheta ||
        !parValid || !perpValid || !imeLeftValid || !imeRightValid || !imuValid) {
        return std::nullopt;
    }

    OdomInputs in;
    in.tUs = *tUs;
    in.dt = *dt;
    in.dsPar = *dsPar;
    in.dsPerp = *dsPerp;
    in.dsLeft = *dsLeft;
    in.dsRight = *dsRight;
    in.dTheta = *dTheta;
    in.parValid = *parValid;
    in.perpValid = *perpValid;
    in.imeLeftValid = *imeLeftValid;
    in.imeRightValid = *imeRightValid;
    in.imuValid = *imuValid;

    return in;
}

/**
 * @brief Reads an odom.csv row.
 *
 * @param row Columns, in ekfLogHeader(EkfLogStream::ODOM) order.
 * @return std::optional<OdomRecord> The record, nothing if a column doesn't parse.
 */
std::optional<OdomRecord> odomRecord(const std::vector<std::string>& row) {
    // time
    const std::optional<int64_t> tUs = intValue(row[0]);
    // state x, y, theta, v_x, v_y, omega from column 1
    const std::optional<OdomEkf::State> state = matrixValue<OdomEkf::State>(row, 1);
    // covariance row by row from column 7
    const std::optional<OdomEkf::Cov> cov = matrixValue<OdomEkf::Cov>(row, 7);
    // row gate counters from column 43, rejected then offered
    const std::optional<int64_t> rejectedPar = intValue(row[43]);
    const std::optional<int64_t> rejectedPerp = intValue(row[44]);
    const std::optional<int64_t> rejectedIme = intValue(row[45]);
    const std::optional<int64_t> rejectedImu = intValue(row[46]);
    const std::optional<int64_t> offeredPar = intValue(row[47]);
    const std::optional<int64_t> offeredPerp = intValue(row[48]);
    const std::optional<int64_t> offeredIme = intValue(row[49]);
    const std::optional<int64_t> offeredImu = intValue(row[50]);
    // this cycle's slip and predict-only flags
    const std::optional<bool> slipThisCycle = boolValue(row[51]);
    const std::optional<bool> predictOnly = boolValue(row[52]);

    // if a column doesn't parse return nothing
    if (!tUs || !state || !cov || !rejectedPar || !rejectedPerp || !rejectedIme || !rejectedImu ||
        !offeredPar || !offeredPerp || !offeredIme || !offeredImu || !slipThisCycle || !predictOnly) {
        return std::nullopt;
    }

    OdomRecord record;
    record.tUs = *tUs;
    record.state = *state;
    record.cov = *cov;
    record.health.rejectedPar = static_cast<uint32_t>(*rejectedPar);
    record.health.rejectedPerp = static_cast<uint32_t>(*rejectedPerp);
    record.health.rejectedIme = static_cast<uint32_t>(*rejectedIme);
    record.health.rejectedImu = static_cast<uint32_t>(*rejectedImu);
    record.health.offeredPar = static_cast<uint32_t>(*offeredPar);
    record.health.offeredPerp = static_cast<uint32_t>(*offeredPerp);
    record.health.offeredIme = static_cast<uint32_t>(*offeredIme);
    record.health.offeredImu = static_cast<uint32_t>(*offeredImu);
    record.health.slipThisCycle = *slipThisCycle;
    record.health.predictOnly = *predictOnly;

    return record;
}

/**
 * @brief Reads a main.csv or reset.csv row.
 *
 * @param row Columns tUs, x, y, theta, then the covariance row by row.
 * @return std::optional<StampedPose> The pose, nothing if a column doesn't parse.
 */
std::optional<StampedPose> stampedPoseRecord(const std::vector<std::string>& row) {
    // tUs, x, y, theta
    const std::optional<int64_t> tUs = intValue(row[0]);
    const std::optional<double> x = doubleValue(row[1]);
    const std::optional<double> y = doubleValue(row[2]);
    const std::optional<double> theta = doubleValue(row[3]);

    // covariance row by row from column 4
    const std::optional<Eigen::Matrix3d> cov = matrixValue<Eigen::Matrix3d>(row, 4);

    // if a column doesn't parse return nothing
    if (!tUs || !x || !y || !theta || !cov) {
        return std::nullopt;
    }

    StampedPose pose;
    pose.tUs = *tUs;
    pose.pose = Pose{*x, *y, *theta};
    pose.cov = *cov;

    return pose;
}

/**
 * @brief Reads an update.csv row.
 *
 * @param row Columns, in ekfLogHeader(EkfLogStream::UPDATE) order.
 * @return std::optional<UpdateRecord> The record, nothing if a column doesn't parse or the source is out of range.
 */
std::optional<UpdateRecord> updateRecord(const std::vector<std::string>& row) {
    // cycle, measurement time and source, pose, covariance from column 6, health, then the gate result
    const std::optional<int64_t> cycleUs = intValue(row[0]);
    const std::optional<int64_t> tUs = intValue(row[1]);
    const std::optional<int64_t> source = intValue(row[2]);
    const std::optional<double> x = doubleValue(row[3]);
    const std::optional<double> y = doubleValue(row[4]);
    const std::optional<double> theta = doubleValue(row[5]);
    const std::optional<Eigen::Matrix3d> cov = matrixValue<Eigen::Matrix3d>(row, 6);
    const std::optional<int64_t> healthFlags = intValue(row[15]);
    const std::optional<bool> accepted = boolValue(row[16]);
    const std::optional<double> nis = doubleValue(row[17]);
    const std::optional<bool> tooOld = boolValue(row[18]);

    // if a column doesn't parse return nothing
    if (!cycleUs || !tUs || !source || !x || !y || !theta ||
        !cov || !healthFlags || !accepted || !nis || !tooOld) {
        return std::nullopt;
    }

    // if the source isn't a MeasurementSource return nothing
    if (*source < 0 || *source >= static_cast<int64_t>(MEASUREMENT_SOURCE_COUNT)) {
        return std::nullopt;
    }

    UpdateRecord record;
    record.cycleUs = *cycleUs;
    record.measurement.tUs = *tUs;
    record.measurement.source = static_cast<MeasurementSource>(*source);
    record.measurement.pose = Pose{*x, *y, *theta};
    record.measurement.cov = *cov;
    record.measurement.healthFlags = static_cast<uint32_t>(*healthFlags);
    record.result.accepted = *accepted;
    record.result.nis = *nis;
    record.tooOld = *tooOld;

    // result time and source from the measurement
    record.result.tUs = record.measurement.tUs;
    record.result.source = record.measurement.source;

    return record;
}

/**
 * @brief Reads a truth.csv row.
 *
 * @param row Columns tUs, x, y, theta.
 * @return std::optional<TruthRecord> The record, nothing if a column doesn't parse.
 */
std::optional<TruthRecord> truthRecord(const std::vector<std::string>& row) {
    // tUs, x, y, theta
    const std::optional<int64_t> tUs = intValue(row[0]);
    const std::optional<double> x = doubleValue(row[1]);
    const std::optional<double> y = doubleValue(row[2]);
    const std::optional<double> theta = doubleValue(row[3]);

    // if a column doesn't parse return nothing
    if (!tUs || !x || !y || !theta) {
        return std::nullopt;
    }

    TruthRecord record;
    record.tUs = *tUs;
    record.pose = Pose{*x, *y, *theta};
    return record;
}

/**
 * @brief Reads an event.csv row.
 *
 * @param row Columns tUs, event.
 * @return std::optional<EventRecord> The record, nothing if the time doesn't parse or the name isn't resume, pause or cap.
 */
std::optional<EventRecord> eventRecord(const std::vector<std::string>& row) {
    const std::optional<int64_t> tUs = intValue(row[0]);

    // if the time doesn't parse return nothing
    if (!tUs) {
        return std::nullopt;
    }

    EventRecord record;
    record.tUs = *tUs;

    // event name to its EkfLogEvent if the name isn't known return nothing
    if (row[1] == "resume") {
        record.event = EkfLogEvent::RESUME;
    }
    else if (row[1] == "pause") {
        record.event = EkfLogEvent::PAUSE;
    }
    else if (row[1] == "cap") {
        record.event = EkfLogEvent::CAP;
    }
    else {
        return std::nullopt;
    }

    return record;
}

/**
 * @brief Reads one stream's file and parses every row into a record.
 *
 * @tparam Record Record type the parser returns.
 * @tparam Parse Function taking a row and returning std::optional<Record>.
 * @param dir Run folder.
 * @param stream Stream to read.
 * @param required If false, a missing file reads as no records.
 * @param parse Parser for this stream's rows.
 * @param out Vector the records are added to.
 * @return bool False if the file doesn't read or a row doesn't parse.
 */
template<class Record, class Parse>
bool readRecords(const std::string& dir, EkfLogStream stream, bool required, Parse parse, std::vector<Record>& out) {
    const auto rows = readRows(dir, stream, required);

    // if the file doesn't read return false
    if (!rows) {
        return false;
    }

    // parse each row into a record
    out.reserve(rows->size());
    for (const std::vector<std::string>& row : *rows) {
        const std::optional<Record> record = parse(row);

        // if a row doesn't parse return false
        if (!record) {
            return false;
        }
        out.push_back(*record);
    }

    return true;
}

}

std::optional<EkfLog> readEkfLog(const std::string& dir) {
    EkfLog log;

    // every stream's rows parsed into its records, truth.csv may be missing
    const bool ok = readRecords(dir, EkfLogStream::SAMPLE, true, sampleRecord, log.samples)
                    && readRecords(dir, EkfLogStream::HEADING, true, headingRecord, log.heading)
                    && readRecords(dir, EkfLogStream::INPUTS, true, inputsRecord, log.inputs)
                    && readRecords(dir, EkfLogStream::ODOM, true, odomRecord, log.odom)
                    && readRecords(dir, EkfLogStream::MAIN, true, stampedPoseRecord, log.main)
                    && readRecords(dir, EkfLogStream::UPDATE, true, updateRecord, log.updates)
                    && readRecords(dir, EkfLogStream::RESET, true, stampedPoseRecord, log.resets)
                    && readRecords(dir, EkfLogStream::TRUTH, false, truthRecord, log.truth)
                    && readRecords(dir, EkfLogStream::EVENT, true, eventRecord, log.events);

    // if a stream doesn't read or a row doesn't parse return nothing
    if (!ok) {
        return std::nullopt;
    }

    return log;
}

bool writeEkfLog(const EkfLog& log, const std::string& dir) {
    EkfLogger logger;

    // open unpaused so every stream writes as-is without injecting a synthetic resume event
    if (!logger.open(dir, false)) {
        return false;
    }

    std::size_t written = 0;
    const auto pace = [&]() {
        // every half queue of rows wait for the writer thread to take them
        ++written;
        if (written % (EKF_LOG_QUEUE_MAX / 2) == 0) {
            logger.waitForWriter();
        }
    };

    // every event in order
    for (const EventRecord& event : log.events) {
        logger.logEvent(event.tUs, event.event);
        pace();
    }

    // every other stream's records in order
    for (const SerialLink::Sample& sample : log.samples) {
        logger.logSample(sample);
        pace();
    }
    for (const HeadingRecord& heading : log.heading) {
        logger.logHeading(heading.t0Us, heading.t1Us, heading.dTheta);
        pace();
    }
    for (const OdomInputs& input : log.inputs) {
        logger.logInputs(input);
        pace();
    }
    for (const OdomRecord& odom : log.odom) {
        logger.logOdom(odom.tUs, odom.state, odom.cov, odom.health);
        pace();
    }
    for (const StampedPose& pose : log.main) {
        logger.logMain(pose);
        pace();
    }
    for (const UpdateRecord& update : log.updates) {
        logger.logUpdate(update);
        pace();
    }
    for (const StampedPose& pose : log.resets) {
        logger.logReset(pose);
        pace();
    }
    for (const TruthRecord& truth : log.truth) {
        logger.logTruth(truth.tUs, truth.pose);
        pace();
    }

    // write what's left and return false if a row was dropped or capped
    logger.close();
    return logger.dropped() == 0 && !logger.isCapped();
}

ReplayHeadingSource::ReplayHeadingSource(const std::vector<HeadingRecord>& records) {
    // store each logged interval's answer, keyed by its start and end
    for (const HeadingRecord& record : records) {
        m_byInterval[{record.t0Us, record.t1Us}] = record.dTheta;
    }
}

std::optional<double> ReplayHeadingSource::headingIncrement(int64_t t0Us, int64_t t1Us) const {
    const auto found = m_byInterval.find({t0Us, t1Us});

    // if this interval wasn't logged count a miss and return nothing
    if (found == m_byInterval.end()) {
        ++m_misses;
        return std::nullopt;
    }
    return found->second;
}

std::size_t ReplayHeadingSource::misses() const {
    return m_misses;
}
