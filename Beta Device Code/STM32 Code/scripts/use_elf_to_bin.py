# PlatformIO extra script (see extra_scripts in platformio.ini). Windows' Smart App Control blocks the toolchain's
# unsigned arm-none-eabi-objcopy.exe, which builds the .bin to flash. When it can't run, this swaps in elf_to_bin.py,
# which does the same job in Python. Where objcopy runs, nothing changes.
import subprocess
from pathlib import Path

Import("env")  # type: ignore[name-defined]  # noqa: F821, provided by PlatformIO (SCons)


def _objcopy_runs() -> bool:
    try:
        return subprocess.run([env.subst("$OBJCOPY"), "--version"], capture_output=True).returncode == 0  # noqa: F821
    except OSError:
        return False


if not _objcopy_runs():
    script = Path(env.subst("$PROJECT_DIR")) / "scripts" / "elf_to_bin.py"  # noqa: F821
    print(f"arm-none-eabi-objcopy can't run here (blocked by Smart App Control?), building the .bin with {script.name}")
    env.Replace(OBJCOPY=f'"$PYTHONEXE" "{script}"')  # noqa: F821
