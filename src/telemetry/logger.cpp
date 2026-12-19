#include "telemetry/logger.hpp"
#include "devices.hpp"
#include "lemlib/logger/logger.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <new>

namespace telemetry {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// Timing. The sampler takes a row every period (10 ms); while disabled only every kDisabledEvery periods; while the
// ring is over kSlowFill full (the SD card fell behind) every other period, until it drains below kFastFill.
constexpr std::uint32_t kDisabledEvery = 10;
// Rows the ring holds while the SD card is busy.
constexpr std::uint32_t kRingMs = 4000;
constexpr double kSlowFill = 0.6;
constexpr double kFastFill = 0.2;
// The writer wakes every kWriterPollMs, writes once kWriteBytes are waiting, and flushes at least every kFlushMs, so
// a power-off loses at most about that much.
constexpr std::uint32_t kWriterPollMs = 20;
constexpr std::uint32_t kFlushMs = 500;
constexpr std::size_t kBufferBytes = 64 * 1024;
constexpr std::size_t kWriteBytes = 16 * 1024;
// A value and its comma.
constexpr std::size_t kMaxValueChars = 34;
// One "# key,value" line.
constexpr std::size_t kMaxNoteChars = 128;

// PointWeaver mark: the id in the low 32 bits, the millis it was set at in the high 32. kNoMark before the first.
constexpr std::uint64_t kNoMark = ~std::uint64_t{0};
std::atomic<std::uint64_t> pw_mark{kNoMark};

struct Column {
    const char* name;
    // 0: written as an integer.
    int decimals;
};

// Every row starts with these.
constexpr Column kLeadColumns[] = {
    // pros::millis(): since the program started.
    {"time_ms", 0},
    // Since autonomous last started; -1 before.
    {"auton_ms", 0},
    // Latest telemetry::mark() id; -1 before the first of this auton.
    {"pw_mark", 0},
    // pros::millis() when it was set; -1 before.
    {"pw_mark_ms", 0},
    // chassis.isInMotion().
    {"in_motion", 0},
    {"competition_controller_connected", 0},
    {"field_control", 0},
    {"competition_switch", 0},
    {"autonomous", 0},
    {"disabled", 0},
    {"in_match", 0},
    {"battery_mV", 0},
    {"battery_pct", 1},
    {"battery_mA", 0},
    // chassis.poseResets(): setPose calls so far.
    {"pose_resets", 0},
    // The last setPose's correction, field frame (new - old); 0 after a skipped goal reset.
    {"pose_reset_dx_in", 3},
    {"pose_reset_dy_in", 3},
    // Goal resets skipped: no contact / too far off, or a donut that left its goal.
    {"pose_reset_skips", 0},
    // Rows lost because the ring was full (the SD card fell far behind).
    {"dropped_rows", 0},
};
constexpr std::size_t kLeadCount = sizeof(kLeadColumns) / sizeof(kLeadColumns[0]);

// Then these for each motor port, as port_<n>_<name>.
constexpr Column kPortColumns[] = {
    // Degrees (encoder units are set to degrees).
    {"position", 2},
    // rpm of the cartridge.
    {"velocity", 1},
    // Applied.
    {"voltage_mV", 0},
    {"temperature_C", 0},
    {"current_mA", 0},
    // Degrees.
    {"target_position", 2},
    // rpm.
    {"target_velocity", 0},
};
constexpr std::size_t kPortCount = sizeof(kPortColumns) / sizeof(kPortColumns[0]);

// Then the registered fields.
constexpr int kFieldDecimals = 4;

/** One value with its decimals, trailing zeros trimmed ("12.5", "0", "nan"). Returns the length written. */
std::size_t put_value(char* out, double value, int decimals) {
    if (!std::isfinite(value)) {
        std::memcpy(out, "nan", 3);
        return 3;
    }
    if (std::fabs(value) >= 1e9) {
        const int n = std::snprintf(out, kMaxValueChars - 1, "%.6g", value);
        return n > 0 ? static_cast<std::size_t>(n) : 0;
    }
    if (decimals == 0) {
        const int n = std::snprintf(out, kMaxValueChars - 1, "%lld", static_cast<long long>(std::llround(value)));
        return n > 0 ? static_cast<std::size_t>(n) : 0;
    }
    int n = std::snprintf(out, kMaxValueChars - 1, "%.*f", decimals, value);
    if (n <= 0) {
        return 0;
    }
    while (n > 1 && out[n - 1] == '0') {
        --n;
    }
    if (out[n - 1] == '.') {
        --n;
    }
    if (n == 2 && out[0] == '-' && out[1] == '0') {
        out[0] = '0';
        n = 1;
    }
    return static_cast<std::size_t>(n);
}

/** Copies name with only letters, digits, '-' and '_' kept, so it can go in a file name; "run" if nothing is left. */
void file_safe(char* out, std::size_t size, const char* name) {
    std::size_t n = 0;
    for (const char* c = name != nullptr ? name : ""; *c != '\0' && n + 1 < size; ++c) {
        const bool ok =
            (*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') || *c == '-' || *c == '_';
        out[n++] = ok ? *c : '_';
    }
    if (n == 0 && size > 3) {
        std::memcpy(out, "run", 3);
        n = 3;
    }
    out[n] = '\0';
}

}

/** An int reading, or NaN for PROS_ERR. */
double int_or_nan(std::int32_t value) {
    return value == PROS_ERR ? kNaN : static_cast<double>(value);
}

/**
 * PointWeaver's hook, once at the top of an auton's run(): which exported route this code is. It goes into the run's
 * CSV as "# route,<name>" (in the metadata above the header row when it arrives before the file opens, else before
 * the next row). Only stores the name, so it costs nothing on the motion path.
 */
void route(const char* name) {
    logger.route(name);
}

/**
 * PointWeaver's hook, right after every chassis motion call, wait and reset: the latest id and the pros::millis() it
 * was set at go on every row as pw_mark and pw_mark_ms (-1 before the first mark of an auton), and PointWeaver maps
 * the id back to its code. Only stores the value.
 */
void mark(int id) {
    const std::uint64_t ms = pros::millis();
    pw_mark.store((ms << 32) | static_cast<std::uint32_t>(id));
}

/** A logger writing to `directory`, one row every `period` ms. */
Logger::Logger(const char* directory, std::uint32_t period) : directory_(directory), period_(period) {}

/** Runs hook in the sampler before each row's fields are read (to refresh a cache they share). */
void Logger::set_row_hook(void (*hook)()) {
    row_hook_ = hook;
}

/**
 * Adds every port of a motor (or group) as port_<n>_<column> columns, skipping ports already attached. Before start()
 * only.
 */
bool Logger::attach(pros::AbstractMotor* motor) {
    if (motor == nullptr || started_) {
        return false;
    }
    bool attached = false;
    const std::vector<std::int8_t> ports = motor->get_port_all();
    for (std::size_t index = 0; index < ports.size(); ++index) {
        if (motor_port_count_ >= motor_ports_.size()) {
            break;
        }
        const std::int8_t port = ports[index];
        bool duplicate = false;
        for (std::size_t i = 0; i < motor_port_count_; ++i) {
            const int existing_port = motor_ports_[i].port < 0 ? -motor_ports_[i].port : motor_ports_[i].port;
            const int current_port = port < 0 ? -port : port;
            if (existing_port == current_port) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) {
            motor_ports_[motor_port_count_++] = {motor, static_cast<std::uint8_t>(index), port};
            attached = true;
        }
    }
    return attached;
}

/** Adds a column read by callback(context) every row, unless the name is taken. Before start() only. */
bool Logger::register_field(const char* name, FieldCallback callback, const void* context) {
    if (name == nullptr || callback == nullptr || field_count_ >= fields_.size() || started_) {
        return false;
    }
    for (std::size_t i = 0; i < field_count_; ++i) {
        if (std::strcmp(fields_[i].name, name) == 0) {
            return false;
        }
    }
    fields_[field_count_++] = {name, callback, context};
    return true;
}

/** Lead columns, port columns and fields. */
std::size_t Logger::column_count() const {
    return kLeadCount + motor_port_count_ * kPortCount + field_count_;
}

/**
 * Fixes the columns, allocates the RAM ring and starts the tasks: the sampler just below the motion code's priority,
 * the writer below everything that does real work.
 */
void Logger::start() {
    if (started_) {
        return;
    }
    started_ = true;
    columns_ = column_count();
    capacity_ = kRingMs / std::max<std::uint32_t>(period_, 1) + 1;
    slot_run_.reset(new (std::nothrow) std::uint32_t[capacity_]);
    slot_values_.reset(new (std::nothrow) double[capacity_ * columns_]);
    column_decimals_.reset(new (std::nothrow) std::int8_t[columns_]);
    if (!slot_run_ || !slot_values_ || !column_decimals_) {
        lemlib::infoSink()->warn("Telemetry: not enough memory for the log ring");
        return;
    }
    std::size_t c = 0;
    for (const Column& column : kLeadColumns) {
        column_decimals_[c++] = static_cast<std::int8_t>(column.decimals);
    }
    for (std::size_t port = 0; port < motor_port_count_; ++port) {
        for (const Column& column : kPortColumns) {
            column_decimals_[c++] = static_cast<std::int8_t>(column.decimals);
        }
    }
    for (std::size_t i = 0; i < field_count_; ++i) {
        column_decimals_[c++] = kFieldDecimals;
    }

    pros::Task sampler([this] { sample_loop(); }, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "Log sample");
    pros::Task writer([this] { write_loop(); }, TASK_PRIORITY_MIN + 1, TASK_STACK_DEPTH_DEFAULT, "Log write");
}

/** Starts a new file from the next row on. autonomous: also restarts auton_ms and clears the PointWeaver mark. */
void Logger::begin_run(const char* name, bool autonomous) {
    const std::uint32_t now = pros::millis();
    runs_mutex_.take();
    const std::uint32_t id = current_run_.load() + 1;
    Run& run = runs_[id % kMaxRuns];
    run.id = id;
    run.autonomous = autonomous;
    run.start_ms = now;
    file_safe(run.name, sizeof(run.name), name);
    runs_mutex_.give();
    if (autonomous) {
        auton_start_ms_ = now;
        auton_started_ = true;
        pw_mark.store(kNoMark);
    }
    current_run_ = id;
}

/** Stores the route name for the current run's file, newlines flattened. */
void Logger::route(const char* name) {
    route_mutex_.take();
    std::snprintf(route_name_, sizeof(route_name_), "%s", name != nullptr ? name : "");
    for (char* c = route_name_; *c != '\0'; ++c) {
        if (*c == '\n' || *c == '\r') {
            *c = ' ';
        }
    }
    route_run_ = current_run_.load();
    ++route_seq_;
    route_mutex_.give();
}

/**
 * Writes "# key,value" into the current run's log just before its next row, for things that aren't numbers, and
 * prints LOG_NOTE,key,value on the terminal so it shows even without an SD card.
 */
void Logger::note(const char* key, const char* value) {
    if (key == nullptr || value == nullptr) {
        return;
    }
    std::printf("LOG_NOTE,%s,%s\n", key, value);
    notes_mutex_.take();
    if (note_count_ < notes_.size()) {
        notes_[note_count_].run = current_run_.load();
        std::snprintf(notes_[note_count_].key, sizeof(notes_[note_count_].key), "%s", key);
        std::snprintf(notes_[note_count_].value, sizeof(notes_[note_count_].value), "%s", value);
        ++note_count_;
    }
    notes_mutex_.give();
}

// ---- Sampler ----

/**
 * The sampler task: a row every period (every kDisabledEvery periods while disabled, every other one while the ring
 * is over kSlowFill full).
 */
void Logger::sample_loop() {
    std::uint32_t now = pros::millis();
    std::uint32_t tick = 0;
    bool behind = false;
    while (true) {
        const std::size_t fill = (head_.load() + capacity_ - tail_.load()) % capacity_;
        if (fill > capacity_ * kSlowFill) {
            behind = true;
        } else if (fill < capacity_ * kFastFill) {
            behind = false;
        }
        const std::uint32_t every = pros::competition::is_disabled() ? kDisabledEvery : (behind ? 2 : 1);
        const std::uint32_t run = current_run_.load();
        if (run != 0 && tick % every == 0) {
            take_sample(run, pros::millis());
        }
        ++tick;
        pros::Task::delay_until(&now, period_);
    }
}

/**
 * Takes one row into the ring (dropping it if the writer is far behind): the lead columns, every port, then the
 * fields after the row hook. Motor positions are in degrees whatever the motor's encoder units: something after
 * init_devices() (LemLib's calibrate(), most likely) leaves the right drive's ports in rotations, and changing them
 * back could upset whatever set them.
 */
void Logger::take_sample(std::uint32_t run, std::uint32_t now) {
    const std::size_t at = head_.load(std::memory_order_relaxed);
    const std::size_t next = (at + 1) % capacity_;
    if (next == tail_.load(std::memory_order_acquire)) {
        ++dropped_;
        return;
    }
    double* value = &slot_values_[at * columns_];
    const std::uint64_t mark = pw_mark.load();
    const bool field_control = pros::competition::is_field_control();
    const bool competition_switch = pros::competition::is_competition_switch();

    *value++ = now;
    *value++ = auton_started_ ? static_cast<double>(now - auton_start_ms_.load()) : -1.0;
    *value++ = mark == kNoMark ? -1.0 : static_cast<double>(static_cast<std::int32_t>(mark & 0xFFFFFFFFu));
    *value++ = mark == kNoMark ? -1.0 : static_cast<double>(mark >> 32);
    *value++ = chassis.isInMotion() ? 1.0 : 0.0;
    *value++ = pros::competition::is_connected() ? 1.0 : 0.0;
    *value++ = field_control ? 1.0 : 0.0;
    *value++ = competition_switch ? 1.0 : 0.0;
    *value++ = pros::competition::is_autonomous() ? 1.0 : 0.0;
    *value++ = pros::competition::is_disabled() ? 1.0 : 0.0;
    *value++ = field_control || competition_switch ? 1.0 : 0.0;
    *value++ = int_or_nan(pros::battery::get_voltage());
    *value++ = pros::battery::get_capacity();
    *value++ = int_or_nan(pros::battery::get_current());
    *value++ = chassis.poseResets();
    *value++ = chassis.lastResetDx();
    *value++ = chassis.lastResetDy();
    *value++ = chassis.poseResetSkips();
    *value++ = dropped_.load();

    for (std::size_t i = 0; i < motor_port_count_; ++i) {
        pros::AbstractMotor* motor = motor_ports_[i].motor;
        const std::uint8_t index = motor_ports_[i].index;
        const double to_deg = motor->get_encoder_units(index) == pros::MotorUnits::rotations ? 360.0 : 1.0;
        *value++ = motor->get_position(index) * to_deg;
        *value++ = motor->get_actual_velocity(index);
        *value++ = int_or_nan(motor->get_voltage(index));
        *value++ = motor->get_temperature(index);
        *value++ = int_or_nan(motor->get_current_draw(index));
        *value++ = motor->get_target_position(index) * to_deg;
        *value++ = int_or_nan(motor->get_target_velocity(index));
    }

    if (row_hook_ != nullptr) {
        row_hook_();
    }
    for (std::size_t i = 0; i < field_count_; ++i) {
        *value++ = fields_[i].callback(fields_[i].context);
    }

    slot_run_[at] = run;
    head_.store(next, std::memory_order_release);
}

// ---- Writer ----

/** Formats one row of values as a CSV line. Returns its length. */
std::size_t Logger::format_row(char* out, const double* values) const {
    std::size_t n = 0;
    for (std::size_t c = 0; c < columns_; ++c) {
        if (c > 0) {
            out[n++] = ',';
        }
        n += put_value(out + n, values[c], column_decimals_[c]);
    }
    out[n++] = '\n';
    return n;
}

/**
 * Formats the notes waiting for `run` as "# key,value" lines while they fit; a later run's notes (its file isn't open
 * yet), or ones with no room, wait for next time.
 */
std::size_t Logger::format_notes(char* out, std::size_t room, std::uint32_t run) {
    std::size_t n = 0;
    notes_mutex_.take();
    std::size_t kept = 0;
    for (std::size_t i = 0; i < note_count_; ++i) {
        if (notes_[i].run <= run && room - n > kMaxNoteChars) {
            const int length = std::snprintf(out + n, kMaxNoteChars, "# %s,%s\n", notes_[i].key, notes_[i].value);
            n += length > 0 ? std::min<std::size_t>(static_cast<std::size_t>(length), kMaxNoteChars - 1) : 0;
        } else {
            notes_[kept++] = notes_[i];
        }
    }
    note_count_ = kept;
    notes_mutex_.give();
    return n;
}

/** Formats the route line for `run` if it hasn't been written yet and fits. Returns its length. */
std::size_t Logger::format_route(char* out, std::size_t room, std::uint32_t run, std::uint32_t& route_written) {
    std::size_t n = 0;
    route_mutex_.take();
    if (route_seq_ != route_written && route_run_ == run && room > kRouteLength + 16) {
        const int length = std::snprintf(out, kRouteLength + 16, "# route,%s\n", route_name_);
        n = length > 0 ? std::min<std::size_t>(static_cast<std::size_t>(length), kRouteLength + 15) : 0;
        route_written = route_seq_;
    }
    route_mutex_.give();
    return n;
}

/** Takes the next session number from the counter file on the SD card. */
bool Logger::reserve_session(std::uint32_t& id) {
    char counter_path[64]{};
    const int path_length = std::snprintf(counter_path, sizeof(counter_path), "%s/telemetry_session.txt", directory_);
    if (path_length < 0 || static_cast<std::size_t>(path_length) >= sizeof(counter_path)) {
        return false;
    }

    unsigned long previous = 0;
    std::FILE* counter = std::fopen(counter_path, "r");
    if (counter != nullptr) {
        const int result = std::fscanf(counter, "%lu", &previous);
        std::fclose(counter);
        if (result != 1) {
            previous = 0;
        }
    }

    id = static_cast<std::uint32_t>(previous + 1);
    counter = std::fopen(counter_path, "w");
    if (counter == nullptr) {
        return false;
    }
    const bool written = std::fprintf(counter, "%lu\n", static_cast<unsigned long>(id)) >= 0;
    std::fclose(counter);
    return written;
}

/** Writes the CSV header row. */
bool Logger::write_header(std::FILE* file) {
    for (std::size_t i = 0; i < kLeadCount; ++i) {
        if (std::fprintf(file, i == 0 ? "%s" : ",%s", kLeadColumns[i].name) < 0) {
            return false;
        }
    }
    for (std::size_t i = 0; i < motor_port_count_; ++i) {
        const int port = motor_ports_[i].port < 0 ? -motor_ports_[i].port : motor_ports_[i].port;
        for (const Column& column : kPortColumns) {
            if (std::fprintf(file, ",port_%d_%s", port, column.name) < 0) {
                return false;
            }
        }
    }
    for (std::size_t i = 0; i < field_count_; ++i) {
        if (std::fprintf(file, ",%s", fields_[i].name) < 0) {
            return false;
        }
    }
    return std::fputc('\n', file) != EOF;
}

/**
 * Opens the file for a run: /usd/telemetry_<NNNN>_<name>.csv with "# key,value" metadata (the route too, if route()
 * came first), then the header row. A run overwritten by newer ones before the writer got here is named "run".
 */
std::FILE* Logger::open_run(std::uint32_t run, std::uint32_t& route_written) {
    Run info;
    runs_mutex_.take();
    info = runs_[run % kMaxRuns];
    runs_mutex_.give();
    if (info.id != run) {
        info = Run{};
        info.id = run;
        std::snprintf(info.name, sizeof(info.name), "run");
    }

    if (pros::usd::is_installed() == 0) {
        return nullptr;
    }
    file_mutex_.take();
    std::uint32_t session = 0;
    std::FILE* file = nullptr;
    char path[96]{};
    if (reserve_session(session)) {
        std::snprintf(path, sizeof(path), "%s/telemetry_%04lu_%s.csv", directory_, static_cast<unsigned long>(session),
                      info.name);
        file = std::fopen(path, "w");
    }
    if (file != nullptr) {
        bool ok =
            std::fprintf(file,
                         "# session_id,%lu\n"
                         "# run,%s\n"
                         "# mode,%s\n"
                         "# run_start_ms,%lu\n"
                         "# period_ms,%lu\n"
                         "# disabled_period_ms,%lu\n",
                         static_cast<unsigned long>(session), info.name, info.autonomous ? "autonomous" : "driver",
                         static_cast<unsigned long>(info.start_ms), static_cast<unsigned long>(period_),
                         static_cast<unsigned long>(period_ * kDisabledEvery)) >= 0;
        char route_line[kRouteLength + 16];
        const std::size_t route_length = format_route(route_line, sizeof(route_line), run, route_written);
        ok = ok && (route_length == 0 || std::fwrite(route_line, 1, route_length, file) == route_length);
        ok = ok && write_header(file);
        if (ok) {
            std::fflush(file);
        } else {
            std::fclose(file);
            file = nullptr;
        }
    }
    file_mutex_.give();
    if (file != nullptr) {
        std::printf("LOG_FILE,%s\n", path);
    } else {
        lemlib::infoSink()->warn("Telemetry: unable to open a log file for run {}", info.name);
    }
    return file;
}

/**
 * The writer task: formats the ring's rows into a big buffer and hands it to the SD card once kWriteBytes wait,
 * flushing (what survives a power-off) at least every kFlushMs; a new run finishes the old file and opens the next.
 * fflush's result isn't trusted to mean a failed write; a failed fwrite ends the run's log.
 */
void Logger::write_loop() {
    std::unique_ptr<char[]> buffer(new (std::nothrow) char[kBufferBytes]);
    if (!buffer) {
        lemlib::infoSink()->warn("Telemetry: not enough memory for the write buffer");
        return;
    }
    const std::size_t row_room = columns_ * kMaxValueChars + 2;
    const std::size_t extra_room = kMaxNotes * kMaxNoteChars + kRouteLength + 16;
    std::size_t length = 0;
    std::FILE* file = nullptr;
    std::uint32_t file_run = 0;
    std::uint32_t route_written = 0;
    std::uint32_t last_flush = pros::millis();

    const auto write = [&](bool sync) {
        if (file != nullptr) {
            file_mutex_.take();
            const bool ok = length == 0 || std::fwrite(buffer.get(), 1, length, file) == length;
            if (sync) {
                std::fflush(file);
            }
            file_mutex_.give();
            if (!ok) {
                lemlib::infoSink()->warn("Telemetry: write failed, this run's log stops here");
                file_mutex_.take();
                std::fclose(file);
                file_mutex_.give();
                file = nullptr;
            }
        }
        length = 0;
    };

    while (true) {
        std::size_t at = tail_.load(std::memory_order_relaxed);
        while (at != head_.load(std::memory_order_acquire)) {
            const std::uint32_t run = slot_run_[at];
            if (run != file_run) {
                write(true);
                if (file != nullptr) {
                    file_mutex_.take();
                    std::fclose(file);
                    file_mutex_.give();
                }
                file_run = run;
                file = open_run(run, route_written);
                last_flush = pros::millis();
            }
            if (file != nullptr) {
                if (kBufferBytes - length < row_room + extra_room) {
                    write(false);
                }
                length += format_route(buffer.get() + length, kBufferBytes - length, file_run, route_written);
                length += format_notes(buffer.get() + length, kBufferBytes - length, file_run);
                length += format_row(buffer.get() + length, &slot_values_[at * columns_]);
            }
            at = (at + 1) % capacity_;
            tail_.store(at, std::memory_order_release);
            if (length >= kWriteBytes) {
                write(false);
            }
        }
        const std::uint32_t now = pros::millis();
        if (now - last_flush >= kFlushMs) {
            write(true);
            last_flush = now;
        }
        pros::delay(kWriterPollMs);
    }
}

/**
 * Prints every telemetry_*.csv on the SD card over the terminal between LOG_DUMP markers (tools/pull-logs.ps1
 * collects them). Holds the SD card while it runs.
 */
void Logger::dump() {
    if (pros::usd::is_installed() == 0) {
        std::printf("LOG_DUMP_ERROR,sd_not_installed\n");
        return;
    }

    char file_list[4096]{};
    if (pros::usd::list_files("/", file_list, sizeof(file_list)) < 0) {
        std::printf("LOG_DUMP_ERROR,list_files_failed\n");
        return;
    }

    file_mutex_.take();
    char* file_name = file_list;
    while (*file_name != '\0') {
        char* line_end = std::strchr(file_name, '\n');
        if (line_end != nullptr) {
            *line_end = '\0';
        }

        if (std::strncmp(file_name, "telemetry_", 10) == 0 && std::strstr(file_name, ".csv") != nullptr) {
            char path[96]{};
            std::snprintf(path, sizeof(path), "/usd/%s", file_name);
            std::FILE* file = std::fopen(path, "r");
            if (file != nullptr) {
                std::printf("LOG_DUMP_BEGIN,%s\n", file_name);
                char line[256];
                while (std::fgets(line, sizeof(line), file) != nullptr) {
                    std::printf("%s", line);
                    pros::delay(2);
                }
                std::fclose(file);
                std::printf("LOG_DUMP_END,%s\n", file_name);
            }
        }

        if (line_end == nullptr) {
            break;
        }
        file_name = line_end + 1;
    }
    file_mutex_.give();
    std::printf("LOG_DUMP_COMPLETE\n");
}

}
