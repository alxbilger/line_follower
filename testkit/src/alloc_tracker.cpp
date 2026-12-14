// Replacement of the global allocation functions. See alloc_tracker.hpp.
#include "testkit/alloc_tracker.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>

#include "sim/alloc_scope.hpp"

namespace testkit::alloc {

namespace {

constexpr std::uint32_t kMagic = 0xA110C8EDu;
enum class Kind : std::uint8_t { Scalar = 1, Array = 2 };
enum class State : std::uint8_t { Live = 1, Freed = 2 };

struct alignas(16) Header {
    std::uint32_t magic;
    Kind kind;
    State state;
    std::size_t size;
};
static_assert(sizeof(Header) == 16);

constexpr std::size_t kCanarySize = 16;
constexpr unsigned char kCanaryByte = 0xFD;  // guard bytes after each block
constexpr unsigned char kFreedByte = 0xDD;   // freed blocks in quarantine

unsigned char* canary_of(Header* header) {
    return reinterpret_cast<unsigned char*>(header + 1) + header->size;
}

bool canary_intact(Header* header) {
    const unsigned char* canary = canary_of(header);
    for (std::size_t i = 0; i < kCanarySize; ++i) {
        if (canary[i] != kCanaryByte) return false;
    }
    return true;
}

struct ErrorRecord {
    const char* what;
    const void* pointer;
    std::size_t size;
};
constexpr std::size_t kMaxErrors = 64;

// Plain globals: zero-initialised before any dynamic initialisation, so
// they are usable by allocations made during static initialisation.
Counters g_counters;
bool g_quarantine = false;
ErrorRecord g_errors[kMaxErrors];
int g_window_depth = 0;
std::size_t g_fw_allocations = 0;
std::size_t g_fw_bytes = 0;

void record_error(const char* what, const void* pointer, std::size_t size) noexcept {
    if (g_counters.errors < kMaxErrors) g_errors[g_counters.errors] = {what, pointer, size};
    ++g_counters.errors;
}

void* allocate(std::size_t size, Kind kind) {
    void* raw = std::malloc(sizeof(Header) + size + kCanarySize);
    if (raw == nullptr) throw std::bad_alloc();
    auto* header = static_cast<Header*>(raw);
    header->magic = kMagic;
    header->kind = kind;
    header->state = State::Live;
    header->size = size;
    std::memset(canary_of(header), kCanaryByte, kCanarySize);
    ++g_counters.allocations;
    ++g_counters.live_blocks;
    g_counters.live_bytes += size;
    if (g_window_depth > 0 && sim::detail::sim_code_depth == 0) {
        ++g_fw_allocations;
        g_fw_bytes += size;
    }
    return header + 1;
}

void release(void* pointer, Kind kind) noexcept {
    if (pointer == nullptr) return;
    auto* header = static_cast<Header*>(pointer) - 1;
    if (header->magic != kMagic) {
        record_error("delete of a pointer that was not returned by new", pointer, 0);
        return;  // do not touch it
    }
    if (header->state == State::Freed) {
        record_error("double delete (this block was already deleted)", pointer, header->size);
        return;
    }
    if (header->kind != kind) {
        record_error(kind == Kind::Scalar ? "delete used on memory allocated with new[] (use delete[])"
                                          : "delete[] used on memory allocated with new (use delete)",
                     pointer, header->size);
    }
    if (!canary_intact(header)) {
        record_error("heap buffer overflow: something wrote past the end of this block", pointer, header->size);
    }
    header->state = State::Freed;
    ++g_counters.deallocations;
    --g_counters.live_blocks;
    g_counters.live_bytes -= header->size;
    if (g_quarantine) {
        std::memset(header + 1, kFreedByte, header->size);  // make use-after-free visible
    } else {
        header->magic = 0;
        std::free(header);
    }
}

}  // namespace

Counters counters() noexcept { return g_counters; }
void set_quarantine(bool enabled) noexcept { g_quarantine = enabled; }

std::string describe_errors(std::size_t first_error) {
    std::string out;
    for (std::size_t i = first_error; i < g_counters.errors && i < kMaxErrors; ++i) {
        char line[160];
        std::snprintf(line, sizeof line, "  heap error: %s [block %p, %zu bytes]\n", g_errors[i].what,
                      g_errors[i].pointer, g_errors[i].size);
        out += line;
    }
    return out;
}

Scope::Scope() noexcept : start_(g_counters) {}
std::ptrdiff_t Scope::leaked_blocks() const noexcept {
    return static_cast<std::ptrdiff_t>(g_counters.live_blocks) - static_cast<std::ptrdiff_t>(start_.live_blocks);
}
std::size_t Scope::allocations() const noexcept { return g_counters.allocations - start_.allocations; }
std::size_t Scope::errors() const noexcept { return g_counters.errors - start_.errors; }
std::string Scope::error_report() const { return describe_errors(start_.errors); }

FirmwareWindow::FirmwareWindow() noexcept { ++g_window_depth; }
FirmwareWindow::~FirmwareWindow() { --g_window_depth; }
std::size_t firmware_allocations() noexcept { return g_fw_allocations; }
std::size_t firmware_allocated_bytes() noexcept { return g_fw_bytes; }
void reset_firmware_allocations() noexcept {
    g_fw_allocations = 0;
    g_fw_bytes = 0;
}

}  // namespace testkit::alloc

// ---- Global replacements -------------------------------------------------
namespace ta = testkit::alloc;

void* operator new(std::size_t size) { return ta::allocate(size, ta::Kind::Scalar); }
void* operator new[](std::size_t size) { return ta::allocate(size, ta::Kind::Array); }

void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
    try {
        return ta::allocate(size, ta::Kind::Scalar);
    } catch (...) {
        return nullptr;
    }
}
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
    try {
        return ta::allocate(size, ta::Kind::Array);
    } catch (...) {
        return nullptr;
    }
}

void operator delete(void* p) noexcept { ta::release(p, ta::Kind::Scalar); }
void operator delete[](void* p) noexcept { ta::release(p, ta::Kind::Array); }
void operator delete(void* p, std::size_t) noexcept { ta::release(p, ta::Kind::Scalar); }
void operator delete[](void* p, std::size_t) noexcept { ta::release(p, ta::Kind::Array); }
void operator delete(void* p, const std::nothrow_t&) noexcept { ta::release(p, ta::Kind::Scalar); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { ta::release(p, ta::Kind::Array); }
