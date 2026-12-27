import os
import re
import shutil
import subprocess
import json
from pathlib import Path

# --- 1. Configuration & Paths ---
SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent.parent
WORKSPACE_DIR = SCRIPT_DIR / "vex_mpc_workspace"
OUTPUT_DIR = WORKSPACE_DIR / "firmware_ready"
HEADERS_DIR = WORKSPACE_DIR / "solvers_ready"
PROJECT_FIRMWARE_DIR = PROJECT_ROOT / "firmware"
PROJECT_SOLVER_INCLUDE_DIR = PROJECT_ROOT / "include" / "control" / "solvers"
TARGET_SPEC_PATH = SCRIPT_DIR / "armv7a-vex-v5-softfp.json"
GENERATED_TARGETS_DIR = WORKSPACE_DIR / "_generated_targets"

# Runtime selection:
# - nostd: builds core/alloc/panic_abort only and avoids pulling Rust std/TLS
# - std: keeps the old behavior for comparison/debugging
RUST_RUNTIME = os.environ.get("OPEN_VEX_RUST_RUNTIME", "nostd").strip().lower()
SYNC_TO_PROJECT = os.environ.get("OPEN_SYNC_TO_PROJECT", "1").strip().lower() not in {"0", "false", "no"}

def resolve_toolchain_bin():
    env_override = os.environ.get("PROS_TOOLCHAIN_BIN")
    if env_override:
        candidate = Path(env_override)
        if candidate.exists():
            return candidate

    appdata = Path(os.environ.get("APPDATA", ""))
    ide_roots = [
        "Antigravity",
        "Code",
        "Code - Insiders",
        "VSCodium",
    ]
    for ide_root in ide_roots:
        candidate = appdata / ide_root / "User" / "globalStorage" / "sigbots.pros" / "install" / "pros-toolchain-windows" / "usr" / "bin"
        if candidate.exists():
            return candidate

    raise FileNotFoundError(
        "Could not locate the PROS toolchain. Set PROS_TOOLCHAIN_BIN to the "
        "directory containing arm-none-eabi-gcc.exe."
    )

TOOLCHAIN_BIN = resolve_toolchain_bin()
PROS_GCC = str(TOOLCHAIN_BIN / "arm-none-eabi-gcc.exe")
PROS_AR = str(TOOLCHAIN_BIN / "arm-none-eabi-ar.exe")
PROS_OBJCOPY = str(TOOLCHAIN_BIN / "arm-none-eabi-objcopy.exe")

def ensure_workspace_exists():
    if not WORKSPACE_DIR.exists():
        raise FileNotFoundError(
            f"Expected generated solver workspace at '{WORKSPACE_DIR}'. "
            "Run Utilities/OpEn-Solver-Gen/main.py first."
        )

def generate_target_spec():
    GENERATED_TARGETS_DIR.mkdir(parents=True, exist_ok=True)
    with TARGET_SPEC_PATH.open("r", encoding="utf-8") as f:
        target = json.load(f)

    if RUST_RUNTIME == "std":
        target["metadata"]["std"] = True
        build_std_components = "std,panic_abort"
        print("[WARN] Building solver archives with Rust std. This mode has previously "
              "pulled TLS/panic runtime code into the library and caused mpc_new() aborts on PROS.")
    elif RUST_RUNTIME == "nostd":
        target["metadata"]["std"] = False
        build_std_components = "core,alloc,panic_abort"
    else:
        raise ValueError(
            f"Unsupported OPEN_VEX_RUST_RUNTIME='{RUST_RUNTIME}'. Use 'nostd' or 'std'."
        )

    generated_target = GENERATED_TARGETS_DIR / f"armv7a-vex-v5-softfp-{RUST_RUNTIME}.json"
    with generated_target.open("w", encoding="utf-8") as f:
        json.dump(target, f, indent=2)
        f.write("\n")

    return generated_target, build_std_components

def generate_vexos_stubs():
    print("\n--- Generating VEXos Stub Library for PROS Cold Package ---")
    
    stub_c_code = """
#include <stdint.h>

extern void delay(const uint32_t milliseconds);

void vexTasksRun(void) {
    delay(2);
}
"""
    stub_c_path = WORKSPACE_DIR / "vexos_stubs.c"
    stub_o_path = WORKSPACE_DIR / "vexos_stubs.o"
    stub_a_path = OUTPUT_DIR / "libvexos_stubs.a"

    with stub_c_path.open("w", encoding="utf-8") as f:
        f.write(stub_c_code)

    print("   -> Compiling stubs with arm-none-eabi-gcc (softfp)...")
    gcc_cmd = [
        PROS_GCC, "-c", "-Os", "-mfloat-abi=softfp", "-mfpu=neon-fp16",
        str(stub_c_path), "-o", str(stub_o_path)
    ]
    subprocess.run(gcc_cmd, check=True)

    print("   -> Archiving into libvexos_stubs.a...")
    ar_cmd = [PROS_AR, "rcs", str(stub_a_path), str(stub_o_path)]
    subprocess.run(ar_cmd, check=True)

    stub_c_path.unlink()
    stub_o_path.unlink()
    print(f"   -> Success! Stubs library placed in: {stub_a_path}")

def patch_libc_imports(filepath):
    if not filepath.exists():
        return
    with filepath.open("r", encoding="utf-8") as f:
        content = f.read()
    patched_content = re.sub(r'use\s+libc::\s*\{([^}]+)\};', r'use ::core::ffi::{\1};', content)
    if content != patched_content:
        with filepath.open("w", encoding="utf-8") as f:
            f.write(patched_content)
        print(f"      [Patched] libc imports in: {filepath.name}")

def patch_vfp_abi(filepath):
    if not filepath.exists():
        return
    with filepath.open("r", encoding="utf-8") as f:
        content = f.read()
    target_str = '.compile("icasadi");'
    replacement_str = '.flag("-Os").flag("-mfloat-abi=softfp").flag("-mfpu=neon-fp16").compile("icasadi");'
    if target_str in content:
        patched_content = content.replace(target_str, replacement_str)
        with filepath.open("w", encoding="utf-8") as f:
            f.write(patched_content)
        print(f"      [Patched] PROS-compatible softfp ABI added to: {filepath.name}")

def extract_headers(solver_name, solver_dir):
    print("   -> Extracting C/C++ API headers...")
    for root, dirs, files in os.walk(solver_dir):
        if "target" in root or "icasadi_" in root or ".cargo" in root:
            continue
        for file in files:
            if file.endswith(".h") or file.endswith(".hpp"):
                shutil.copy2(Path(root) / file, HEADERS_DIR / file)
                print(f"      [Copied Header] {file}")

def compile_solver(solver_name, target_spec_path, build_std_components):
    print(f"\n--- Processing {solver_name} ---")
    solver_dir = WORKSPACE_DIR / solver_name
    icasadi_dir = solver_dir / f"icasadi_{solver_name}"
    
    print("   -> Applying VEXos patches...")
    patch_libc_imports(solver_dir / "src" / "lib.rs")
    patch_libc_imports(icasadi_dir / "src" / "lib.rs")
    patch_vfp_abi(icasadi_dir / "build.rs")

    env = os.environ.copy()
    # The cc-rs crate looks for CC_<target> where target uses hyphens, not underscores
    # For target armv7a-vex-v5-softfp, it looks for CC_armv7a-vex-v5-softfp
    env["CC_armv7a-vex-v5-softfp"] = PROS_GCC
    env["AR_armv7a-vex-v5-softfp"] = PROS_AR
    
    temp_target_dir = Path(os.environ.get("TEMP", r"C:\temp")) / f"v5_{solver_name}"
    env["CARGO_TARGET_DIR"] = str(temp_target_dir)

    print("   -> Cross-compiling for custom armv7a-vex-v5-softfp target...")
    build_cmd = [
        "cargo", "+nightly", "build", 
        "--target", str(target_spec_path), "--release",
        "-Z", f"build-std={build_std_components}",
        "-Z", "json-target-spec"
    ]
    result = subprocess.run(build_cmd, cwd=solver_dir, env=env, capture_output=True, text=True)
    
    if result.returncode != 0:
        print(f"      [ERROR] Compilation failed for {solver_name}!\n{result.stderr}")
        return

    compiled_lib = temp_target_dir / "armv7a-vex-v5-softfp" / "release" / f"lib{solver_name}.a"
    if compiled_lib.exists():
        dest_lib = OUTPUT_DIR / f"lib{solver_name}.a"
        
        print("   -> Resolving PROS linker conflicts (redefining _boot)...")
        objcopy_cmd = [PROS_OBJCOPY, "--redefine-sym", "_boot=_rust_boot", str(compiled_lib), str(dest_lib)]
        
        try:
            subprocess.run(objcopy_cmd, check=True, capture_output=True, text=True)
            print(f"   -> Success! Extracted and patched static lib to: {dest_lib}")
            extract_headers(solver_name, solver_dir)
        except subprocess.CalledProcessError as e:
            print(f"      [ERROR] Objcopy failed to patch the library!\n{e.stderr}")
    else:
        print(f"      [ERROR] Could not find compiled library at {compiled_lib}")

    print(f"   -> Cleaning up temporary files in: {temp_target_dir}")
    try:
        shutil.rmtree(temp_target_dir, ignore_errors=True)
    except Exception as e:
        print(f"      [WARNING] Could not completely delete {temp_target_dir}: {e}")

def sync_outputs_to_project():
    if not SYNC_TO_PROJECT:
        print("\n--- Skipping project sync (OPEN_SYNC_TO_PROJECT=0) ---")
        return

    print("\n--- Syncing generated assets into the PROS project ---")
    PROJECT_FIRMWARE_DIR.mkdir(parents=True, exist_ok=True)
    PROJECT_SOLVER_INCLUDE_DIR.mkdir(parents=True, exist_ok=True)

    for lib in OUTPUT_DIR.glob("*.a"):
        shutil.copy2(lib, PROJECT_FIRMWARE_DIR / lib.name)
        print(f"   -> Copied library: {lib.name}")

    for header in HEADERS_DIR.glob("*"):
        if header.suffix not in {".h", ".hpp"}:
            continue
        shutil.copy2(header, PROJECT_SOLVER_INCLUDE_DIR / header.name)
        print(f"   -> Copied header: {header.name}")

def main():
    ensure_workspace_exists()

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    HEADERS_DIR.mkdir(parents=True, exist_ok=True)
    target_spec_path, build_std_components = generate_target_spec()
    print(f"Using PROS toolchain in: {TOOLCHAIN_BIN}")
    print(f"Using target spec: {target_spec_path}")
    print(f"Using Rust runtime mode: {RUST_RUNTIME}")
    
    generate_vexos_stubs()
    
    ignore_dirs = {"firmware_ready", "solvers_ready", "_generated_targets", "__pycache__"}
    solvers = [
        d.name for d in WORKSPACE_DIR.iterdir()
        if d.is_dir() and d.name not in ignore_dirs
    ]
    for solver in solvers:
        compile_solver(solver, target_spec_path, build_std_components)

    sync_outputs_to_project()
        
    print(f"\nAll operations complete!\nLibraries (.a) are in: '{OUTPUT_DIR}'\nHeaders (.h/.hpp) are in: '{HEADERS_DIR}'")

if __name__ == "__main__":
    main()
