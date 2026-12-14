# C++ practical session: a line-follower firmware

Work in pairs. C++20, standard library only.

## Objective

The firmware of a small line-following robot was written in C style for an
Arduino board, during the previous sessions. It is incomplete and badly
structured: global variables everywhere, no clear ownership, several
features missing.

You will **rewrite this firmware in C++**, in `student/`, so that it:

1. does everything described in [SPEC.md](SPEC.md), which is checked by the
   acceptance tests;
2. is built from small classes with one job each, and the control logic can
   be unit tested without the hardware;
3. supports a second sensor board without touching the control logic.

Then you will fix a class with memory-management bugs (`memory_lab/`).

The robot is simulated: the code in `sim/` behaves like an Arduino board
with two motors, two encoders and line sensors. You don't need a robot.

## Project layout

```
SPEC.md            what the firmware must do: read it
legacy/            the original Arduino firmware, cloned in task 1 (to read, not to modify)
arduino_compat/    lets the legacy code run on the simulated board (do not modify)
student/src/       your firmware
student/tests/     your unit tests
student/DESIGN.md  your class diagram and answers
memory_lab/        the memory exercise (task 9)
sim/               the simulated board (do not modify)
testkit/           test framework (do not modify)
acceptance/        acceptance tests (do not modify)
firmware_api/      the entry point your firmware must provide
```

The only fixed interface is in `firmware_api/include/fw/firmware.hpp`. Your
code must define:

```cpp
std::unique_ptr<fw::Firmware> fw::make_firmware(sim::Board& board);
```

It builds your firmware. The tests then call its `loop()` method every 100 µs
of simulated time, and destroy it at the end. Everything else is up to you.

## Build and run

CMake ≥ 3.20 and a C++20 compiler (GCC ≥ 11, Clang ≥ 14, MSVC 2022).

First, clone the original firmware into `legacy/`:

```sh
git clone --branch seance3_scheduler https://github.com/akruszew/ISM_robot.git legacy
```

Then build:

```sh
cmake -S . -B build
cmake --build build
```

Executables are in `build/bin/` (`build/bin/Debug/` with Visual Studio).

| Executable | Runs |
|---|---|
| `acceptance_student` | the acceptance tests on your firmware |
| `student_tests` | your unit tests (`student/tests/*.cpp`) |
| `run_student` | one simulation of your firmware; writes `run.csv` (telemetry) and `run.svg` (trajectory, open it in a browser). Options at the top of `tools/run.cpp`. |
| `run_legacy` | one simulation of the legacy firmware |
| `memory_lab_tests` | the memory lab tests |

A test executable takes an optional filter: `acceptance_student fault` runs
only the tests whose name contains "fault".

Re-run the first `cmake` command after adding a `.cpp` file.

## Constraints

* Standard library only.
* Only your hardware classes include `sim/board.hpp`. The control logic
  (speed controller, state machine, steering) does not.
* No `new` or `delete` in your code: use values, references and smart
  pointers.
* No heap allocation after `make_firmware()` returns (SPEC §4). A test checks
  it. `std::string`, a growing `std::vector` or a `std::function` can
  allocate.
* No global variables, except constants.

## Tasks

Do them in order. Commit after each one.

### Task 1: understand the legacy code

Clone the legacy firmware and build (see above). Run `run_legacy` and open
`run.svg`: the robot does not follow the line well. Its telemetry is not in
the format of SPEC §2, so `run_legacy` reports it as "not in the SPEC
format". Your firmware will follow the spec.

Read `legacy/src/` and `legacy/include/` (comments in French). List what each
file is responsible for: this is the list of the classes you will need. The
pin numbers and the behaviour are the same as in SPEC.md, but some features
are missing (see the TODOs).

**Question 1** (answer in `student/DESIGN.md`): the tests create a new
firmware, on a new board, for each test, all in the same program. Why would
this fail with the legacy code from the second test on? Point at the lines
responsible.

### Task 2: design

Before writing code, draw your class diagram in `student/DESIGN.md`. It must
contain at least:

* **hardware classes**, one per device (motor, encoder, line sensor, driver
  fault input). Each one is described by an **abstract base class** (pure
  virtual functions) and has an implementation that uses `sim::Board`;
* a **speed controller** and a **wheel** (one motor + one encoder + one
  controller);
* a **state machine**;
* a **firmware class** deriving from `fw::Firmware`, which owns all the
  objects above.

Show inheritance, and which object owns or only uses which other one.

### Task 3: hardware classes

Write the abstract classes and their `sim::Board` implementations.

* **Motor**: takes a voltage in the robot frame (positive = robot goes
  forward), limits it to ±9 V, handles the mirrored left motor (SPEC §1.2),
  and can coast. Its destructor leaves the motor coasting.
* **Encoder**: counts ticks in an interrupt handler: a lambda that captures
  `this`, given to `Board::attach_interrupt`. A method returns the ticks
  counted since the last call. This read happens while interrupts are
  disabled: write a small RAII class whose constructor calls
  `no_interrupts()` and destructor calls `interrupts()`. The destructor of the
  encoder detaches its interrupt.
* **Line sensor**: returns where the line is: `None`, `Left`, `Centre` or
  `Right`.
* **Driver fault input**: tells whether the motor driver reports a fault.

The pin numbers are in SPEC §1.1. Make these classes non-copyable (`= delete`)
and be able to explain why.

### Task 4: speed controller and filter

These classes don't use the board. Unit test them in `student/tests/`.

* **Time**: `Board::micros()` wraps around every 71 minutes, and in the
  simulator 2 s after power-on. Write a small type for instants and
  durations whose difference is correct across the wrap-around. Unit test it
  across the wrap.
* **`PiController<T>`**: a proportional-integral controller, as a **class
  template**. `T` is constrained to floating-point types with the
  `std::floating_point` concept. Output limited to [min, max], with
  anti-windup: the integral stops growing while the output is saturated.
  Unit test it with `float` and with `double`.
* **`MovingAverage<T, N>`**: the mean of the last `N` values, stored in a
  `std::array` (no heap). Use it to smooth the measured speed.

### Task 5: wheel

A **Wheel** uses a motor and an encoder (references to the abstract classes)
and owns a controller. Every 50 ms it measures its speed in ticks/s and
updates the motor voltage towards a target speed.

Unit test it with fake motor and encoder classes written in your test file.

Check: write a temporary `make_firmware()` that drives both wheels at
150 ticks/s. The acceptance test `speed` must pass (the others don't yet).

### Task 6: state machine

A **StateMachine** class implements SPEC §3: states, transitions, the 5 s
timeout in LOST. It does not use the board: give it inputs (time, line seen,
driver fault, received command) and let it tell the rest of the firmware
what to do (for example through a small abstract `Actions` class that the
firmware implements).

Unit test at least: START with and without the line, the LOST timeout,
a fault from any state, ACK while the fault is still present.

### Task 7: the firmware

Write the firmware class and `make_firmware()`:

* it owns the hardware objects, the wheels and the state machine;
* `loop()` reads the commands, runs the control every 50 ms and prints
  telemetry every 100 ms (SPEC §2), without allocating;
* destroying it leaves the motors coasting and no interrupt attached. Think
  about the order of the members: they are destroyed in reverse order.

Done when all acceptance tests pass, except the `rev B` ones.

### Task 8: second sensor board

Implement SPEC §1.5: a sensor board with three analog sensors. Add a second
implementation of your line sensor class. At start-up, the firmware reads
pin 41 and creates one sensor or the other (held by a
`std::unique_ptr` to the abstract class).

Done when all acceptance tests pass, including `rev B`. If you had to change
the state machine or the wheel, your design can be improved: explain why in
`DESIGN.md`.

### Task 9: memory lab

Follow `memory_lab/README.md`.

## Common errors

| Symptom | Cause |
|---|---|
| `sim::HardwareError: ...` | wrong use of the board; the message names the pin and the call |
| `loop() returned with interrupts disabled` | `no_interrupts()` without `interrupts()`, e.g. an early `return` |
| the robot spins on itself | the left motor is mirrored (SPEC §1.2) |
| the speed stays below the target | friction: a P controller alone is not enough, you need the integral term |
| `N heap allocation(s) made by the firmware` | a `std::string`, a growing container or a `std::function` in `loop()` |
| the `shutdown` test fails | an interrupt handler still attached to a destroyed object |
