# OpEn Solver Generation & Cross-Compilation Notes

## Python Environment

Use Python 3.13.9 (or a tested CasADi + `opengen` environment) inside a dedicated virtual environment when regenerating solvers. Always perform a full clean regeneration (clear `vex_mpc_workspace/`, then run `main.py` followed by `cross_compile_all.py`) whenever modifying cost functions, dynamics, or horizon lengths.

## Embedded ARMv7-A / PROS Linking Notes

1. **Single Solver Archive Per Cold Package**: Generated OpEn solver archives are Rust `staticlib` archives. Linking multiple `libstack*.a` archives into the PROS cold image simultaneously introduces conflicting Rust runtime symbols and causes `mpc_new()` to trigger a data abort during initialization. Keep `MPC_SELECTED_STACK` and `MPC_SELECTED_HORIZON` in the root `Makefile` synchronized with `include/control/mpc_config.hpp` so only the active archive is linked.
2. **Absolute Linker Symbols in `v5-common.ld`**: `__heap_end` and `__stack_top` must be defined using `ABSOLUTE(...)` so they resolve to fixed VEX V5 memory addresses rather than section-relative offsets inside `.bss`. Rust's allocator reads these symbols directly; section-relative offsets corrupt heap bounds inside `dlmalloc`.
3. **Disjoint Heap Regions**: The Rust allocator heap is kept disjoint from the PROS/newlib heap—stopping just before the PROS heap (`0x04A00000`) in the cold image, or using the remainder of `HOT_MEMORY` up to `0x07FFFFFF` in the hot image.
4. **Default `nostd` Runtime**: `cross_compile_all.py` defaults to `OPEN_VEX_RUST_RUNTIME=nostd`, building only `core`, `alloc`, and `panic_abort` to avoid pulling Rust `std` / TLS machinery into PROS.

## Project Staging

`cross_compile_all.py` stages compiled artifacts directly into the PROS project by default:
- Static libraries → `firmware/*.a`
- C/C++ bindings → `include/control/solvers/*.h`, `*.hpp`

Set `OPEN_SYNC_TO_PROJECT=0` to restrict output to `vex_mpc_workspace/firmware_ready/`.

To use the solvers in another PROS project, copy `Makefile` and `common.mk` from the root of this repo, and `v5-common.ld` and `hot-cold-asset.mk` from `firmware/`.
