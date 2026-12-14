# Memory lab

`log_buffer.hpp` contains a small buffer class, `LogBuffer`, that manages its
memory with `new[]` and `delete`, and a `Sink` class hierarchy. It compiles,
but it contains **six** memory-management bugs.

The tests in `tests/memory_lab_tests.cpp` (do not modify them) use a heap
tracker that detects leaks, double deletes, `new[]` freed with `delete`, and
writes past the end of a block. Without it, these bugs would crash the
program later, corrupt memory silently, or go unnoticed.

Write your answers in `ANSWERS.md`.

## Step 1: predict

Read `log_buffer.hpp` and, **before running the tests**, write for each of
the 8 tests whether you expect it to pass, and why.

## Step 2: run and explain

Run `memory_lab_tests --each`. For each error reported, write the line
responsible and the C++ rule it breaks.

## Step 3: fix

Fix `log_buffer.hpp` by writing the **Rule of Five** yourself: destructor,
copy constructor, copy assignment, move constructor, move assignment. Don't
use `std::vector` or smart pointers here: the goal is to write what they do
for you. Keep the public interface. All 8 tests must pass.

## Step 4: questions

1. Test 7 fails if the move constructor is missing or is not `noexcept`. Why
   does `std::vector` care?
2. What does your copy assignment do with `b = b`?
3. If `LogBuffer` stored its records in a `std::vector<Record>`, which of the
   five special member functions would you still need to write?
4. Test 8: why does `Sink` need a virtual destructor?
