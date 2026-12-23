# Legs – shared firmware code

Both legs run the same kind of firmware on a Seeed XIAO ESP32-C3 (LD2410 radar, two taster buttons, micro-ROS over Wi-Fi).
The code they have in common lives here, so a fix only has to be made once.

```text
Legs/
  leg.ini               shared PlatformIO settings ([leg_common])
  LegCommon/            shared library
    src/button.*          debounced button press detection
    src/radar.*           LD2410 handling
    src/micro_ros_node.*  micro-ROS Wi-Fi transport and publishers
  LeftLeg/LeftLegEsp32c3/   left leg project: main.cpp (pins, topics, wiring)
  RightLeg/RightLegEsp32c3/ right leg project: main.cpp (pins, topics, wiring)
```

Each leg project's `platformio.ini` pulls in the shared settings:

```ini
[platformio]
extra_configs = ../../leg.ini

[env:seeed_xiao_esp32c3]
extends = leg_common
```

`leg_common` adds `LegCommon` to `lib_deps` as `symlink://../../LegCommon`,
so `#include "radar.h"` etc. keep working in each leg's `main.cpp`.

## Adding code for only one leg

- Put new sources in that leg's own `src/` and `include/` folders. They are built only for that leg.
- To change settings for one leg, add them under its `[env:seeed_xiao_esp32c3]` section. Values set there override `leg_common`.
- To add a library for one leg, extend the shared list instead of replacing it:
  ```ini
  lib_deps = ${leg_common.lib_deps}
             some/extra-library
  ```
- To change a shared class for one leg, wrap or subclass it in that leg's project rather than editing `LegCommon`.

## Adding code for both legs

Add the files to `Legs/LegCommon/src/`. Both leg projects pick them up on their next build.
