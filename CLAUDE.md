# PrusaSlicer - GOO Export Fork

## Build
```bash
cd build && cmake --build . --target PrusaSlicer -- -j$(sysctl -n hw.ncpu)
```

## Project Structure
- `src/libslic3r/PrintConfig.cpp` — Config option definitions (`init_sla_params()`)
- `src/libslic3r/PrintConfig.hpp` — Config option struct declarations
- `src/libslic3r/Format/GOO.cpp` — GOO archive format exporter
- `src/libslic3r/SLAPrintSteps.cpp` — SLA print pipeline steps
- `src/PrusaSlicer.cpp` — CLI entry point
- `src/CLI/ProcessActions.cpp` — CLI action processing

## Adding a New Config Option
1. Add definition in `PrintConfig.cpp` inside `PrintConfigDef::init_sla_params()` with label, tooltip, min/max, mode, and default value
2. Declare in `PrintConfig.hpp` inside the appropriate `PRINT_CONFIG_CLASS_DEFINE` block using `((ConfigOptionType, option_name))`
3. Access in GOO exporter via `get_cfg_value_f()`, `get_cfg_value_i()`, or `get_cfg_value_b()`
4. CLI flag: underscores become hyphens (e.g., `bottom_layers` → `--bottom-layers`)

## Key Defaults
- `pad_enable` defaults to **true** — pass `--pad-enable=0` to disable
- `faded_layers` has min=3 enforced, not suitable as bottom layer count
- `bottom_layers` defaults to 4
- `transition_layers` defaults to 0

## GOO Format Notes
- Binary, big-endian format for Elegoo resin printers
- Elegoo printers ignore slicer motion values; they use machine-stored lift/retract settings
- Per-layer motion fields written as zeros per Lychee reference files
