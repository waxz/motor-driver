#pragma once

#include <iostream>
#include <csignal>
#include <atomic>

class SignalHandler {
public:
    // Initialize and register the signal hook
    static void setup() {
        std::signal(SIGINT, handle_signal);
    }

    // Check if the loop should keep spinning
    static bool keep_running() {
        return get_flag().load();
    }

    // Forcefully stop the loop from code if needed
    static void stop() {
        get_flag().store(false);
    }

private:
    // Returns a reference to the atomic flag, initialized safely on first call
    static std::atomic<bool>& get_flag() {
        static std::atomic<bool> m_keep_running(true);
        return m_keep_running;
    }

    // The actual raw callback required by the C standard API
    static void handle_signal(int signal_num) {
        if (signal_num == SIGINT) {
            std::cout << "\n[Ctrl+C detected!] Shutting down safely...\n" << std::flush;
            get_flag().store(false);
        }
    }
};
