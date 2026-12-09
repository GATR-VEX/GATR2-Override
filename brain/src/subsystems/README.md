# Subsystems

Every mechanism on the robot is a subsystem: a class derived from
`subsystems::Subsystem` in
[subsystem.h](../../include/subsystems/subsystem.h).
[subsystem.cpp](subsystem.cpp) builds every subsystem with its ports and
settings, and lists them. Main runs that list:

- `initialize()` calls `subsystems::initializeAll()` once.
- `opcontrol()` does this every loop (20 ms):
  ```cpp
  input = subsystems::readController(master, input); // the controller, read once
  subsystems::handleInputAll(input);                 // buttons -> commands
  subsystems::runAll();                              // commands -> motors
  ```

Each step goes through the list in order. A subsystem that isn't in the list
never runs.

The elevator subsystem ([elevator_subsystem.h](../../include/subsystems/elevator_subsystem.h),
[elevator_subsystem.cpp](elevator_subsystem.cpp)) is the example to copy. It
does exactly what the old elevator code does. It is built but not in the list
yet, because the old code still drives the same motors. `elevator.h`,
`wrist.h` and `endEffector.h` are the old code.

## How a subsystem works

A subsystem has three kinds of functions:

| Kind | Visibility | Does | Called by |
|---|---|---|---|
| Commands, like `zero()` | public | set a flag, nothing else | `handleInput()`, autonomous, macros |
| Helpers, like `moveAbsolute()` | private | drive the motors | `periodic()` only |
| Queries, like `isLowered()` | either | read state, return a value | anyone they're visible to |

And overrides these from `Subsystem`:

- **`initialize()`** (optional). Called once at startup. Set brake modes and
  the starting state here, not in main.
- **`handleInput(input)`** (optional). Called every loop in driver control.
  Maps buttons to commands, and does nothing else.
- **`periodic()`** (required). Called every loop. Carries out what the
  commands asked for and steps any state machine, through the helpers. It
  must return right away.

Flags come in two kinds:

- **Requests** are carried out once, then cleared by `periodic()`. "Move up
  400" is a request.
- **State** lasts across loops. Which step of zeroing the elevator is on is
  state.

## Controller input

`readController()` reads every stick and button once per loop into a
`ControllerState`. Each button has `held` (down now) and `pressed` (went down
this loop). Subsystems read `input`, never the controller directly:

- Every subsystem sees the same buttons in the same loop.
- PROS's `get_digital_new_press()` reports a press only to the first caller,
  so a second subsystem checking the same button would miss it.

Buttons used by subsystems, so two don't claim the same one:

| Button | Subsystem | Command |
|---|---|---|
| Y | elevator | `zero()` |
| A | elevator | `moveBy(400)` |
| B | elevator | `moveBy(-400)` |

## Autonomous

There is no driver, so autonomous calls commands itself and runs the
subsystems in its own loop, without `handleInputAll()`:

```cpp
subsystems::elevator.zero();
while (/* routine running */) {
    subsystems::runAll();
    pros::delay(20);
}
```

`periodic()` has to keep running: zeroing, for example, takes many loops.

## Adding a subsystem

Use the subsystem's name in snake_case, for example `elevator`. Everything
goes in `namespace subsystems`.

1. **Header:** `brain/include/subsystems/{name}_subsystem.h`. Declare the class
   `{Name}Subsystem : public Subsystem`, its `Config`, its commands and its
   instance as `extern`.
2. **Source:** `brain/src/subsystems/{name}_subsystem.cpp`. Include your own
   header first, then define every method the header declares. The build
   compiles every `.cpp` under `brain/src/` by itself.
3. **Build and register it** in `subsystem.cpp`: include your header, build
   the instance with its config, and add `&{name}` to `kSubsystems`.
4. **Add its buttons** to the table above.

The header and source must agree exactly: same names, same namespace, same
parameter types, same `const`. A function declared in the header but defined
under a different name or namespace compiles fine, then fails at link time
with `undefined reference`.

## Where a value goes

- **In `Config`** if someone might change it between matches without reading
  the subsystem: ports, speeds, setpoints, gains. Also anything that differs
  between two instances of the same class. Fields with a usual value get a
  default. The constructor stores it as `config_`, builds the motors from it,
  and does nothing else.
- **A constant in the source** if it's a fact about the mechanism that only
  changes when it's rebuilt: hard-stop positions, timings, button step sizes.
- **A member** if it changes while running: requests and state.

When unsure, start with a constant and move it into `Config` when someone needs
to change it.

## Rules

- **Commands only set flags.** They never touch a motor.
- **Only `periodic()` drives motors**, through the helpers.
- **`handleInput()` only calls commands.**
- **Never block.** No `pros::delay()` and no waiting loops. Anything that
  takes time is a state machine: an `enum class` for the steps and
  `pros::millis()` for timing.
- **Keep motors and flags private.**
- **Don't call `initialize()`, `handleInput()` or `periodic()` yourself.**
  Main does, through the list.

## Example

In `subsystem.cpp`, one field per line:

```cpp
ElevatorSubsystem elevator({
    .left_ports  = {12, -11},
    .right_ports = {-8, 3},
    .speed       = 100, // leave out for the default
});

const std::vector<Subsystem*> kSubsystems{
    &elevator,
};
```

Fields must be listed in the order `Config` declares them.
