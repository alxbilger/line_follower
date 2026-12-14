#pragma once
// LEGACY CODE, written "the C way" in C++ by a former intern.
// It keeps the robot's telemetry history in RAM.
//
// It compiles and works in the intern's demo. It contains
// several memory-management bugs. See memory_lab/README.md.

#include <cstddef>
#include <cstdint>
#include <cstring>

struct Record {
    std::uint32_t time_ms;
    float left;
    float right;
};

// A growable array of records.
class LogBuffer {
public:
    explicit LogBuffer(std::size_t capacity) : data_(new Record[capacity]), capacity_(capacity), size_(0) {}

    ~LogBuffer() { delete data_; }

    void push(const Record& record) {
        if (size_ == capacity_) grow();
        data_[size_++] = record;
    }

    void clear() { size_ = 0; }

    std::size_t size() const { return size_; }
    std::size_t capacity() const { return capacity_; }
    const Record& operator[](std::size_t i) const { return data_[i]; }
    const Record& last() const { return data_[size_ - 1]; }

private:
    void grow() {
        Record* bigger = new Record[capacity_ * 2];
        std::memcpy(bigger, data_, size_ * sizeof(Record));
        data_ = bigger;
        capacity_ *= 2;
    }

    Record* data_;
    std::size_t capacity_;
    std::size_t size_;
};

// Somewhere to send records to.
class Sink {
public:
    ~Sink() {}
    virtual void write(const Record& record) = 0;
};

// Keeps the records in memory.
class MemorySink : public Sink {
public:
    MemorySink() : log_(4) {}
    void write(const Record& record) override { log_.push(record); }
    const LogBuffer& log() const { return log_; }

private:
    LogBuffer log_;
};
