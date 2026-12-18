# lib

Robot code reused across seasons; next season's repo starts with a copy of
this folder. The control board link is in GATR2-Electronics.

| Library | What |
|---|---|
| [locaGATR](locaGATR/README.md) | Robot pose: `getPose()`, `getX()` and so on |
| [navigatr](navigatr/README.md) | Path following: a velocity command toward the next point |
| [EZ-Template](EZ-Template/README.md) | EZ-Template 3.2.2 drive, taking its pose from locaGATR |

## In the PROS project

[lib.mk](lib.mk), in the project `Makefile`:

```make
GATR2_LIB_ROOT ?= ../lib
GATR2_LIBS := locagatr navigatr

# at the bottom, on both sides of common.mk
include $(GATR2_LIB_ROOT)/lib.mk
-include ./common.mk
include $(GATR2_LIB_ROOT)/lib.mk
```

## Adding a library

1. A folder here with its README.
2. `GATR2_LIB_SRC_<name>` and `GATR2_LIB_INC_<name>` in `lib.mk`.
3. A row in the table above.
