#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <string_view>
#include <vector>

#include "testkit/test.hpp"

namespace testkit {

namespace {
struct TestCase {
    const char* name;
    TestFunction fn;
    const char* file;
    int line;
};

std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

int g_failures_in_current_test = 0;

bool matches(std::string_view name, const std::vector<std::string_view>& filters) {
    if (filters.empty()) return true;
    for (auto f : filters) {
        if (!f.empty() && f.front() == '=') {
            if (name == f.substr(1)) return true;  // exact match
        } else if (name.find(f) != std::string_view::npos) {
            return true;
        }
    }
    return false;
}
}  // namespace

Registrar::Registrar(const char* name, TestFunction fn, const char* file, int line) {
    registry().push_back({name, fn, file, line});
}

void report_failure(const char* file, int line, const std::string& message) {
    ++g_failures_in_current_test;
    std::fprintf(stdout, "    %s:%d: %s\n", file, line, message.c_str());
}

}  // namespace testkit

int main(int argc, char** argv) {
    using namespace testkit;
    std::vector<std::string_view> filters;
    bool list = false;
    bool each = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--list") list = true;
        else if (arg == "--each") each = true;
        else filters.push_back(arg);
    }

    int run = 0;
    int failed = 0;
    std::vector<const char*> failed_names;
    for (const TestCase& test : registry()) {
        if (!matches(test.name, filters)) continue;
        if (list) {
            std::printf("%s\n", test.name);
            continue;
        }
        ++run;
        bool ok = true;
        if (each) {
            // Run the test in a fresh process: no state shared between tests.
#ifdef _WIN32
            const std::string command = std::string("\"\"") + argv[0] + "\" \"=" + test.name + "\"\"";
#else
            const std::string command = std::string("\"") + argv[0] + "\" \"=" + test.name + "\"";
#endif
            std::fflush(stdout);
            ok = std::system(command.c_str()) == 0;
        } else {
            std::printf("[ RUN  ] %s\n", test.name);
            std::fflush(stdout);
            g_failures_in_current_test = 0;
            try {
                test.fn();
            } catch (const AbortTest&) {
            } catch (const std::exception& e) {
                report_failure(test.file, test.line, std::string("uncaught exception: ") + e.what());
            } catch (...) {
                report_failure(test.file, test.line, "uncaught unknown exception");
            }
            ok = g_failures_in_current_test == 0;
            std::printf("%s %s\n", ok ? "[  OK  ]" : "[ FAIL ]", test.name);
        }
        if (!ok) {
            ++failed;
            failed_names.push_back(test.name);
        }
    }
    if (list) return 0;
    std::printf("\n%d test(s) run, %d passed, %d failed\n", run, run - failed, failed);
    for (const char* name : failed_names) std::printf("  FAILED: %s\n", name);
    return failed == 0 ? 0 : 1;
}
