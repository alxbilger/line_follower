// Your unit tests go in this folder: every .cpp here is compiled into the
// `student_tests` executable, linked with your firmware library.
//
// Unit tests check one class at a time, without the simulator. If a class
// cannot be tested without a sim::Board, ask yourself why.

#include "testkit/alloc_tracker.hpp"
#include "testkit/test.hpp"

TEST_CASE("example: the test framework works") {
    CHECK(1 + 1 == 2);
    CHECK_EQ(2 * 3, 6);
    CHECK_NEAR(0.1 + 0.2, 0.3, 1e-9);
}

TEST_CASE("example: checking that some code does not allocate") {
    const testkit::alloc::Scope scope;
    int values[4] = {1, 2, 3, 4};
    int sum = 0;
    for (int v : values) sum += v;
    CHECK_EQ(sum, 10);
    CHECK_EQ(scope.allocations(), std::size_t{0});
}
