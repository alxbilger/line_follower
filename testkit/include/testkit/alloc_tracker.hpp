#pragma once
// Heap-allocation tracker. Linking the test kit replaces the global
// operator new / delete of the whole program with checked versions that:
//   - count allocations and live blocks (leak detection);
//   - detect double delete, delete of a pointer that never came from new,
//     new/delete[] or new[]/delete mismatches, and writes past the end of
//     a block (checked when the block is deleted).
// Detected errors are RECORDED instead of crashing the program, so that a
// test can report them.

#include <cstddef>
#include <string>

namespace testkit::alloc {

struct Counters {
    std::size_t allocations = 0;    // calls to new / new[]
    std::size_t deallocations = 0;  // successful calls to delete / delete[]
    std::size_t live_blocks = 0;
    std::size_t live_bytes = 0;
    std::size_t errors = 0;         // double delete, mismatch, bad pointer
};

[[nodiscard]] Counters counters() noexcept;

// When enabled, freed memory is never reused, so that a second delete of
// the same pointer is reliably detected, and it is filled with 0xDD bytes
// so that reading it after delete gives visibly wrong values.
// Off by default.
void set_quarantine(bool enabled) noexcept;

// Human readable description of the errors recorded since `first_error`.
[[nodiscard]] std::string describe_errors(std::size_t first_error = 0);

// Measures what happens between its construction and the calls to its
// member functions:
//
//   testkit::alloc::Scope scope;
//   { LogBuffer log(4); ... }
//   CHECK(scope.leaked_blocks() == 0);
//   CHECK(scope.errors() == 0);
class Scope {
public:
    Scope() noexcept;
    [[nodiscard]] std::ptrdiff_t leaked_blocks() const noexcept;
    [[nodiscard]] std::size_t allocations() const noexcept;
    [[nodiscard]] std::size_t errors() const noexcept;
    [[nodiscard]] std::string error_report() const;

private:
    Counters start_;
};

// Firmware allocation counting: allocations made while a FirmwareWindow
// is open, outside simulator code, are counted as "firmware allocations".
class FirmwareWindow {
public:
    FirmwareWindow() noexcept;
    ~FirmwareWindow();
    FirmwareWindow(const FirmwareWindow&) = delete;
    FirmwareWindow& operator=(const FirmwareWindow&) = delete;
};
[[nodiscard]] std::size_t firmware_allocations() noexcept;
[[nodiscard]] std::size_t firmware_allocated_bytes() noexcept;
void reset_firmware_allocations() noexcept;

}  // namespace testkit::alloc
