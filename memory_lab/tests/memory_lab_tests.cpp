// Memory lab tests. Every test runs with the heap tracker in "quarantine"
// mode: freed memory is never reused and is filled with 0xDD bytes, and
// heap errors are reported instead of crashing.
//
// Run them in separate processes (a broken test cannot corrupt the next):
//     memory_lab_tests --each

#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

#include "log_buffer.hpp"
#include "testkit/alloc_tracker.hpp"
#include "testkit/test.hpp"

namespace {

Record make_record(std::uint32_t i) { return Record{i, static_cast<float>(i) * 0.5f, static_cast<float>(i) * 2.0f}; }

// Checks the heap is clean at the end of a test.
struct HeapCheck {
    HeapCheck() { testkit::alloc::set_quarantine(true); }
    void verify() const {
        CHECK_MSG(scope.errors() == 0, "\n" + scope.error_report());
        CHECK_MSG(scope.leaked_blocks() == 0, std::to_string(scope.leaked_blocks()) + " block(s) leaked");
    }
    testkit::alloc::Scope scope;
};

bool holds(const LogBuffer& log, std::uint32_t first, std::uint32_t count) {
    if (log.size() != count) return false;
    for (std::uint32_t i = 0; i < count; ++i) {
        if (log[i].time_ms != first + i || log[i].right != static_cast<float>(first + i) * 2.0f) return false;
    }
    return true;
}

}  // namespace

TEST_CASE("1. push and read back") {
    HeapCheck heap;
    {
        LogBuffer log(8);
        for (std::uint32_t i = 0; i < 5; ++i) log.push(make_record(i));
        CHECK(holds(log, 0, 5));
        CHECK_EQ(log.last().time_ms, 4u);
    }
    heap.verify();
}

TEST_CASE("2. growing keeps the content and does not leak") {
    HeapCheck heap;
    {
        LogBuffer log(2);
        for (std::uint32_t i = 0; i < 100; ++i) log.push(make_record(i));
        CHECK(holds(log, 0, 100));
        CHECK(log.capacity() >= 100);
    }
    heap.verify();
}

TEST_CASE("3. a zero capacity buffer is usable") {
    HeapCheck heap;
    {
        LogBuffer log(0);
        // One push only: with the bug, a second one would write so far past
        // the end of the block that it would corrupt the real heap and kill
        // the process instead of being reported.
        log.push(make_record(0));
        CHECK(holds(log, 0, 1));
        CHECK(log.capacity() >= 1);
    }
    heap.verify();
}

TEST_CASE("4. a copy is independent of the original") {
    HeapCheck heap;
    {
        LogBuffer original(4);
        for (std::uint32_t i = 0; i < 3; ++i) original.push(make_record(i));
        {
            LogBuffer copy = original;
            copy.clear();
            for (std::uint32_t i = 10; i < 13; ++i) copy.push(make_record(i));
            CHECK(holds(copy, 10, 3));
        }
        CHECK_MSG(holds(original, 0, 3), "modifying (or destroying) the copy changed the original");
    }
    heap.verify();
}

TEST_CASE("5. copy assignment, including self-assignment") {
    HeapCheck heap;
    {
        LogBuffer a(2);
        LogBuffer b(2);
        for (std::uint32_t i = 0; i < 5; ++i) a.push(make_record(i));
        b.push(make_record(42));
        b = a;
        CHECK(holds(b, 0, 5));
        a.push(make_record(5));
        CHECK_MSG(holds(b, 0, 5), "b changed when a was modified");
        LogBuffer& alias = b;
        b = alias;  // self-assignment
        CHECK_MSG(holds(b, 0, 5), "self-assignment destroyed the content");
    }
    heap.verify();
}

TEST_CASE("6. moving transfers the content without allocating") {
    HeapCheck heap;
    {
        LogBuffer source(4);
        for (std::uint32_t i = 0; i < 4; ++i) source.push(make_record(i));
        const testkit::alloc::Scope move_scope;
        LogBuffer target = std::move(source);
        CHECK_MSG(move_scope.allocations() == 0, "a move should steal the buffer, not copy it");
        CHECK(holds(target, 0, 4));
        CHECK_MSG(source.size() == 0, "a moved-from LogBuffer must be empty");  // NOLINT(bugprone-use-after-move)
        source.push(make_record(7));  // and still usable
        CHECK(holds(source, 7, 1));

        LogBuffer other(1);
        other = std::move(target);
        CHECK(holds(other, 0, 4));
    }
    heap.verify();
}

TEST_CASE("7. LogBuffer can live in a std::vector efficiently") {
    // When a vector grows, it moves its elements only if their move
    // constructor cannot throw; otherwise it copies them.
    CHECK_MSG(std::is_nothrow_move_constructible_v<LogBuffer>, "the move constructor is missing or not noexcept");
    HeapCheck heap;
    {
        std::vector<LogBuffer> logs;
        for (std::uint32_t i = 0; i < 10; ++i) {
            logs.emplace_back(1);
            logs.back().push(make_record(i));
        }
        for (std::uint32_t i = 0; i < 10; ++i) CHECK(holds(logs[i], i, 1));
    }
    heap.verify();
}

TEST_CASE("8. destroying a sink through a Sink pointer releases everything") {
    HeapCheck heap;
    {
        std::unique_ptr<Sink> sink = std::make_unique<MemorySink>();
        for (std::uint32_t i = 0; i < 10; ++i) sink->write(make_record(i));
    }
    heap.verify();
}
