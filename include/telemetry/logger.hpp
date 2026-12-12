#pragma once

#include "pros/abstract_motor.hpp"
#include "pros/rtos.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>

// The CSV logger, and PointWeaver's route / mark hooks.
namespace telemetry {

void route(const char* name);
void mark(int id);

double int_or_nan(std::int32_t value);

// CSV logger. A sampler task takes a row every `period` ms (every 100 ms while disabled; every 2 * period while the
// SD card is behind) into a RAM ring; a lowest-priority writer task formats the rows and writes them in big batches,
// flushing about every 0.5 s so a power-off leaves a readable file. Neither ever blocks the caller.
//
// One file per run: begin_run() at the start of autonomous (named after the auton) and of driver control ("driver")
// starts /usd/telemetry_<NNNN>_<name>.csv, NNNN from the counter in /usd/telemetry_session.txt. Nothing is logged
// before the first run starts.
class Logger {
public:
    using FieldCallback = double (*)(const void* context);

    explicit Logger(const char* directory = "/usd", std::uint32_t period = 10);

    bool attach(pros::AbstractMotor* motor);
    bool register_field(const char* name, FieldCallback callback, const void* context = nullptr);
    void set_row_hook(void (*hook)());
    void start();

    void begin_run(const char* name, bool autonomous);
    void route(const char* name);
    void note(const char* key, const char* value);
    void dump();

private:
    static constexpr std::size_t kMaxPorts = 21;
    static constexpr std::size_t kMaxFields = 96;
    // Waiting to be written; more than this are dropped.
    static constexpr std::size_t kMaxNotes = 8;
    // Run infos kept, for runs started faster than the writer catches up.
    static constexpr std::size_t kMaxRuns = 4;
    static constexpr std::size_t kNameLength = 32;
    static constexpr std::size_t kRouteLength = 96;

    struct Note {
        std::uint32_t run;
        char key[32];
        char value[64];
    };

    struct Field {
        const char* name;
        FieldCallback callback;
        const void* context;
    };

    struct MotorPort {
        pros::AbstractMotor* motor;
        std::uint8_t index;
        std::int8_t port;
    };

    struct Run {
        std::uint32_t id = 0;
        bool autonomous = false;
        std::uint32_t start_ms = 0;
        char name[kNameLength]{};
    };

    void sample_loop();
    void write_loop();
    void take_sample(std::uint32_t run, std::uint32_t now);
    std::size_t column_count() const;
    bool reserve_session(std::uint32_t& id);
    std::FILE* open_run(std::uint32_t run, std::uint32_t& route_written);
    bool write_header(std::FILE* file);
    std::size_t format_row(char* out, const double* values) const;
    std::size_t format_notes(char* out, std::size_t room, std::uint32_t run);
    std::size_t format_route(char* out, std::size_t room, std::uint32_t run, std::uint32_t& route_written);

    const char* directory_;
    std::uint32_t period_;
    std::array<MotorPort, kMaxPorts> motor_ports_{};
    std::size_t motor_port_count_ = 0;
    std::array<Field, kMaxFields> fields_{};
    std::size_t field_count_ = 0;
    void (*row_hook_)() = nullptr;
    bool started_ = false;
    // Per column; 0 writes an integer.
    std::unique_ptr<std::int8_t[]> column_decimals_;

    // Ring of rows (sampler -> writer): slot i holds its run id and columnCount() values.
    std::size_t columns_ = 0;
    std::size_t capacity_ = 0;
    std::unique_ptr<std::uint32_t[]> slot_run_;
    std::unique_ptr<double[]> slot_values_;
    // Next slot the sampler fills.
    std::atomic<std::size_t> head_{0};
    // Next slot the writer reads.
    std::atomic<std::size_t> tail_{0};
    std::atomic<std::uint32_t> dropped_{0};

    std::array<Run, kMaxRuns> runs_{};
    // 0: no run yet, nothing logged.
    std::atomic<std::uint32_t> current_run_{0};
    std::atomic<std::uint32_t> auton_start_ms_{0};
    std::atomic<bool> auton_started_{false};
    pros::Mutex runs_mutex_;

    char route_name_[kRouteLength]{};
    // The run route() was called in.
    std::uint32_t route_run_ = 0;
    // Goes up with every route() call.
    std::uint32_t route_seq_ = 0;
    pros::Mutex route_mutex_;

    std::array<Note, kMaxNotes> notes_{};
    std::size_t note_count_ = 0;
    pros::Mutex notes_mutex_;

    // The SD card: the writer and dump() take turns.
    pros::Mutex file_mutex_;
};

}
