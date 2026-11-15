// The actuator board on a PC, face to the Pi (ADR-069): lib/core at 1 kHz in
// real time on the simulated mechanisms of the scenario tests, the robot bus
// on a SocketCAN interface (vcan0 or a real one), the bench console on
// stdin/stdout. galileo_hal_can drives it exactly as the board.
#include <fcntl.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <stdexcept>
#include <string>

#include "sim_board.h"
#include "socketcan.h"

namespace {

constexpr int64_t kMaxLagNs = 100'000'000;

volatile sig_atomic_t g_stop = 0;

void on_signal(int)
{
    g_stop = 1;
}

struct Options {
    std::string channel;
    uint16_t boot_id = 0;
    double rate = 1.0;
    double lift_mm = 12.0;
};

[[noreturn]] void usage(const char *why)
{
    std::fprintf(stderr,
                 "actuators_host: %s\nusage: actuators_host --channel <if> [--boot-id <n>] [--rate <x>]"
                 " [--lift-mm <mm>]\n",
                 why);
    std::exit(2);
}

Options parse(int argc, char **argv)
{
    Options o;
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (i + 1 >= argc) {
            usage(("missing value for " + arg).c_str());
        }
        const char *value = argv[++i];
        char *end = nullptr;
        if (arg == "--channel") {
            o.channel = value;
        } else if (arg == "--boot-id") {
            const unsigned long id = std::strtoul(value, &end, 0);
            if (*end != '\0' || id == 0 || id > 0xFFFF) {
                usage("--boot-id must be 1..0xFFFF");
            }
            o.boot_id = static_cast<uint16_t>(id);
        } else if (arg == "--rate") {
            o.rate = std::strtod(value, &end);
            if (*end != '\0' || !(o.rate > 0.0) || !std::isfinite(o.rate)) {
                usage("--rate must be a positive factor of real time");
            }
        } else if (arg == "--lift-mm") {
            o.lift_mm = std::strtod(value, &end);
            if (*end != '\0' || !(o.lift_mm >= 0.0) || !std::isfinite(o.lift_mm)) {
                usage("--lift-mm is where the carriage stands at power-up, above the switch");
            }
        } else {
            usage(("unknown option " + arg).c_str());
        }
    }
    if (o.channel.empty()) {
        usage("--channel is required");
    }
    if (o.boot_id == 0) {
        std::random_device rng;
        o.boot_id = static_cast<uint16_t>(1u + rng() % 0xFFFFu);
    }
    return o;
}

int64_t now_ns()
{
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<int64_t>(t.tv_sec) * 1'000'000'000 + t.tv_nsec;
}

void sleep_until(int64_t deadline_ns)
{
    const timespec t{static_cast<time_t>(deadline_ns / 1'000'000'000), static_cast<long>(deadline_ns % 1'000'000'000)};
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr) == EINTR && !g_stop) {
    }
}

class Console {
public:
    explicit Console(SimBoard &board) : board_(board)
    {
        open_ = fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK) == 0;
    }

    void poll()
    {
        char buf[256];
        while (open_) {
            const ssize_t n = read(STDIN_FILENO, buf, sizeof buf);
            if (n == 0) {
                open_ = false;  // no console: the board runs on
            }
            if (n <= 0) {
                return;
            }
            for (ssize_t i = 0; i < n; i++) {
                feed(buf[i]);
            }
        }
    }

    void flush()
    {
        if (!board_.uart.empty()) {
            std::fwrite(board_.uart.data(), 1, board_.uart.size(), stdout);
            std::fflush(stdout);
            board_.uart.clear();
        }
    }

private:
    void feed(char c)
    {
        if (c != '\r' && c != '\n') {
            line_ += c;
            return;
        }
        if (line_ == "host truth") {
            board_.uart += "truth lift=" + std::to_string(board_.lift_mm()) + " mm plate=" +
                           std::to_string(board_.ax12.position) + " ticks\r\n";
        } else {
            board_.command(line_);
        }
        line_.clear();
    }

    SimBoard &board_;
    std::string line_;
    bool open_ = false;
};

}  // namespace

int main(int argc, char **argv)
{
    const Options opt = parse(argc, argv);
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    try {
        SocketCan bus(opt.channel);
        SimBoard board(opt.lift_mm, opt.boot_id);
        uint32_t refused = 0;
        board.sys_bus = [&bus, &refused](const can_frame_t &f) {
            if (bus.send(f.id, f.len, f.data) != 0) {
                refused++;
                return -1;
            }
            return 0;
        };
        Console console(board);
        std::printf("actuators_host: %s, boot 0x%04X, x%.2f real time\n", opt.channel.c_str(), opt.boot_id,
                    opt.rate);
        board.start();
        console.flush();

        const int64_t period_ns = static_cast<int64_t>(std::llround(1e6 / opt.rate));
        int64_t next = now_ns();
        uint32_t overruns = 0;
        while (!g_stop) {
            can_frame_t f{};
            while (bus.receive(f.id, f.len, f.data)) {
                board.pi_send(f);
            }
            console.poll();
            board.run_ms(1);
            console.flush();
            next += period_ns;
            const int64_t now = now_ns();
            if (now - next > kMaxLagNs) {
                next = now;
                overruns++;
            } else {
                sleep_until(next);
            }
        }
        std::printf("actuators_host: stopped at %u ms, %u overruns, %u frames refused by %s\n", board.now, overruns,
                    refused, opt.channel.c_str());
    } catch (const std::runtime_error &e) {
        std::fprintf(stderr, "actuators_host: %s\n", e.what());
        return 1;
    }
    return 0;
}
