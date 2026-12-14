#pragma once
// A minimal unit-test framework (STL only).
//
//   TEST_CASE("pi controller saturates") {
//       CHECK(x == 3);                // records a failure, continues
//       CHECK_NEAR(y, 1.5, 1e-6);
//       REQUIRE(ptr != nullptr);      // records a failure, stops this test
//       CHECK_THROWS(f());
//   }
//
// Run all tests:          ./my_tests
// Run matching tests:     ./my_tests pi saturat      (substring filters)
// Run one exact test:      ./my_tests "=pi controller saturates"
// List tests:             ./my_tests --list
// Each test in its own process:  ./my_tests --each

#include <cmath>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>

namespace testkit {

using TestFunction = void (*)();

struct Registrar {
    Registrar(const char* name, TestFunction fn, const char* file, int line);
};

struct AbortTest {};  // thrown by REQUIRE

void report_failure(const char* file, int line, const std::string& message);

template <typename T>
concept Streamable = requires(std::ostream& out, const T& value) { out << value; };

// Prints a value if it can: streamable types as is, enums as numbers.
template <typename T>
void print_value(std::ostream& out, const T& value) {
    if constexpr (Streamable<T>) {
        out << value;
    } else if constexpr (std::is_enum_v<T>) {
        out << "enum value " << static_cast<long long>(value);
    } else {
        out << "?";
    }
}

template <typename A, typename B>
std::string describe_values(const A& a, const B& b) {
    std::ostringstream out;
    out << " (with ";
    print_value(out, a);
    out << " vs ";
    print_value(out, b);
    out << ")";
    return out.str();
}

}  // namespace testkit

#define TESTKIT_CAT2(a, b) a##b
#define TESTKIT_CAT(a, b) TESTKIT_CAT2(a, b)

#define TEST_CASE(name)                                                                              \
    static void TESTKIT_CAT(testkit_case_, __LINE__)();                                              \
    static const ::testkit::Registrar TESTKIT_CAT(testkit_reg_, __LINE__){                           \
        name, &TESTKIT_CAT(testkit_case_, __LINE__), __FILE__, __LINE__};                            \
    static void TESTKIT_CAT(testkit_case_, __LINE__)()

#define CHECK(expr)                                                                                  \
    do {                                                                                             \
        if (!(expr)) ::testkit::report_failure(__FILE__, __LINE__, "CHECK(" #expr ")");               \
    } while (false)

#define CHECK_MSG(expr, msg)                                                                         \
    do {                                                                                             \
        if (!(expr)) ::testkit::report_failure(__FILE__, __LINE__, std::string("CHECK(" #expr "): ") + (msg)); \
    } while (false)

#define REQUIRE(expr)                                                                                \
    do {                                                                                             \
        if (!(expr)) {                                                                               \
            ::testkit::report_failure(__FILE__, __LINE__, "REQUIRE(" #expr ")");                     \
            throw ::testkit::AbortTest{};                                                            \
        }                                                                                            \
    } while (false)

#define REQUIRE_MSG(expr, msg)                                                                       \
    do {                                                                                             \
        if (!(expr)) {                                                                               \
            ::testkit::report_failure(__FILE__, __LINE__, std::string("REQUIRE(" #expr "): ") + (msg)); \
            throw ::testkit::AbortTest{};                                                            \
        }                                                                                            \
    } while (false)

#define CHECK_EQ(a, b)                                                                               \
    do {                                                                                             \
        const auto& testkit_a = (a);                                                                 \
        const auto& testkit_b = (b);                                                                 \
        if (!(testkit_a == testkit_b))                                                               \
            ::testkit::report_failure(__FILE__, __LINE__,                                            \
                                      "CHECK_EQ(" #a ", " #b ")" + ::testkit::describe_values(testkit_a, testkit_b)); \
    } while (false)

#define CHECK_NEAR(a, b, tolerance)                                                                  \
    do {                                                                                             \
        const double testkit_a = static_cast<double>(a);                                             \
        const double testkit_b = static_cast<double>(b);                                             \
        if (!(std::abs(testkit_a - testkit_b) <= (tolerance)))                                       \
            ::testkit::report_failure(__FILE__, __LINE__,                                            \
                                      "CHECK_NEAR(" #a ", " #b ", " #tolerance ")" +                 \
                                          ::testkit::describe_values(testkit_a, testkit_b));         \
    } while (false)

#define CHECK_THROWS(expr)                                                                           \
    do {                                                                                             \
        bool testkit_threw = false;                                                                  \
        try {                                                                                        \
            static_cast<void>(expr);                                                                 \
        } catch (...) {                                                                              \
            testkit_threw = true;                                                                    \
        }                                                                                            \
        if (!testkit_threw) ::testkit::report_failure(__FILE__, __LINE__, "CHECK_THROWS(" #expr ")"); \
    } while (false)
