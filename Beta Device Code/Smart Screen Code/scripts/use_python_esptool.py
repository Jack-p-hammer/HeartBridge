# PlatformIO extra script (see extra_scripts in platformio.ini). Windows' Smart App Control blocks esptool.exe, the
# unsigned launcher pip makes for esptool, which builds the .bin files and flashes them. When it can't run, this runs
# esptool as a Python module instead (python -m esptool), with the same Python PlatformIO runs in. Where esptool.exe
# runs, nothing changes.
import subprocess
import sys

Import("env")  # type: ignore[name-defined]  # noqa: F821, provided by PlatformIO (SCons)


def _esptool_runs(tool: str) -> bool:
    try:
        return subprocess.run([tool, "version"], capture_output=True).returncode == 0
    except OSError:
        return False


_tool = env.subst("$OBJCOPY").strip('"')  # noqa: F821, esptool.exe
if not _esptool_runs(_tool):
    _command = f'"{sys.executable}" -m esptool'
    print("esptool.exe can't run here (blocked by Smart App Control?), running esptool as a Python module")
    env.Replace(OBJCOPY=_command, ERASETOOL=_command)  # noqa: F821
    if env.subst("$UPLOAD_PROTOCOL") in ("", "esptool"):  # noqa: F821
        env.Replace(UPLOADER=_command)  # noqa: F821
