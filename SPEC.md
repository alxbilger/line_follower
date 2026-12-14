# Line follower: specification

What the firmware must do. The acceptance tests
(`acceptance/acceptance_tests.cpp`) check exactly this.

## 1. Hardware

Two wheels, each driven by a DC motor through an H-bridge and fitted with an
encoder. A sensor board under the front of the robot looks at the floor. The
firmware uses them through `sim::Board` (`sim/include/sim/board.hpp`), which
works like the Arduino API.

### 1.1 Pins

| Device | Signal | Pin | `pin_mode` |
|---|---|---|---|
| Left motor | IN1 / IN2 / PWM | 34 / 35 / 12 | Output |
| Right motor | IN1 / IN2 / PWM | 37 / 36 / 8 | Output |
| Left encoder | A (interrupt) / B | 18 / 31 | InputPullup |
| Right encoder | A (interrupt) / B | 19 / 38 | InputPullup |
| Line sensors | see 1.4 and 1.5 | 64, 65 (, 66) | |
| Motor driver fault | **Low = fault** | 40 | Input |
| Sensor board revision | **Low = rev B** | 41 | InputPullup |

### 1.2 Motors

| IN1 | IN2 | Effect |
|---|---|---|
| High | Low | forward, voltage = 12 V × PWM / 255 |
| Low | High | backward |
| Low | Low | coast (free wheel) |

* The voltage must never exceed **±9 V**.
* **The left motor is mounted mirrored**: a positive voltage makes the left
  wheel turn backwards.
* While the driver reports a fault (pin 40 Low), the motors coast whatever
  the commands.

### 1.3 Encoders

360 ticks per revolution. On each **rising edge of A**, B gives the
direction: High, the count goes up; Low, it goes down. Because of the
mirrored mounting, the left encoder counts **down** when the robot moves
forward.

### 1.4 Sensor board rev A: two digital sensors

Pin 41 reads High. Two sensors, left on pin 64 and right on pin 65
(`InputPullup`). Each reads **Low when it sees the black line**. When the
robot is centred on the line, both see it.

### 1.5 Sensor board rev B: three analog sensors

Pin 41 reads Low. Three sensors: left on pin 64, centre on 65, right on 66
(`Input`). `analog_read()` returns 0 to 1023, higher is darker: a sensor sees
the line when its value is **above 500**.

The same firmware must work with both boards. It reads pin 41 once, at
start-up.

## 2. Serial protocol

### 2.1 Commands (PC to robot)

One byte per command. Other bytes are ignored.

| Byte | Command |
|---|---|
| `g` | START |
| `s` | STOP |
| `a` | ACK |

### 2.2 Telemetry (robot to PC)

Every **100 ms** (±2 ms), one line:

```
T,<ms>,<STATE>,<uL>,<uR>,<vL>,<vR>
```

* `ms`: `Board::millis()`
* `STATE`: `INIT`, `IDLE`, `FOLLOW`, `LOST`, `STOPPED` or `FAULT`
* `uL`, `uR`: voltage applied to the left and right motors, in V
* `vL`, `vR`: measured speed of the left and right wheels, in ticks/s

Voltages and speeds are in the **robot frame**: positive means "moves the
robot forward", for both wheels. Example: `T,1200,FOLLOW,2.15,2.20,150.0,148.5`.

Any other line must start with `#`. Lines end with `\n`.

## 3. Behaviour

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> IDLE: no driver fault
    IDLE --> FOLLOW: START [line seen]
    FOLLOW --> LOST: line not seen
    LOST --> FOLLOW: line seen
    LOST --> STOPPED: 5 s in LOST
    FOLLOW --> STOPPED: STOP
    LOST --> STOPPED: STOP
    STOPPED --> IDLE: ACK
    FAULT --> INIT: ACK [no driver fault]
    note right of FAULT: from any state, on driver fault
```

* The motors are off (coasting) in every state except FOLLOW.
* "Line seen" means at least one sensor sees the line.
* START without the line in IDLE is ignored.
* From any state, a driver fault (pin 40 Low) leads to FAULT. Entering FAULT
  prints exactly one line starting with `#FAULT`, for example `#FAULT,driver`.
  ACK while the fault is still present is ignored.
* Any command not shown in the diagram for the current state is ignored.
* After STOP or a driver fault, the motors must be off within 100 ms.
* The LOST timeout is 5 s (±0.2 s).

### 3.1 Following the line (FOLLOW)

Each wheel's speed is regulated (closed loop, updated every **50 ms**)
towards a target that depends on where the line is:

| Line position | Left target | Right target |
|---|---|---|
| centre | 150 ticks/s | 150 ticks/s |
| left | 75 | 225 |
| right | 225 | 75 |

Line position from the sensors that see the line:

| Rev A (2 sensors) | Rev B (3 sensors) | Position |
|---|---|---|
| both | centre only, all three, or left + right | centre |
| left only | left, or left + centre | left |
| right only | right, or right + centre | right |
| none | none | none (go to LOST) |

On a straight line, the measured speed must average 150 ticks/s ±10 %. The
motors have friction, so a proportional controller alone does not reach the
target: use a PI controller.

## 4. Non-functional requirements

* **No heap allocation after `make_firmware()` returns.** Allocating inside
  `make_firmware()` is allowed.
* **`loop()` returns quickly** (no waiting) and **with interrupts enabled**.
* **Time wraps around.** `Board::micros()` is a 32-bit counter. In the
  simulator it wraps 2 s after power-on.
* **Shutdown.** Destroying the firmware leaves the motors coasting and no
  interrupt handler attached. The wheels keep turning for a while, so an
  attached handler would be called on a destroyed object.

## 5. Simulator facts

* The first 0.4 V on a motor are lost to friction; each volt above that
  gives about 86 ticks/s once the speed is stable. The motor takes about
  0.1 s to reach a new speed.
* Misusing the board (a pin used before `pin_mode()`, PWM on a pin that
  doesn't support it...) throws `sim::HardwareError` with an explanation.
