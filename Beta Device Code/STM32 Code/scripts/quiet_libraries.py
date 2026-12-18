# PlatformIO extra script (see extra_scripts in platformio.ini). Keeps the build's warnings to this project's own code:
# - the stm32duino core's and the libraries' own sources (lib_deps, in .pio/libdeps) build with warnings off (-w)
# - every other source (src/, tests/, lib/) sees the core's and the libraries' include folders as system ones
#   (-isystem), so GCC stays quiet about what's in their headers (USBAPI.h's anonymous struct, moteus_protocol.h's
#   variable length arrays, the Moteus library's second HAL_FDCAN_MODULE_ENABLED), but still warns on this project's
#   code with all of platformio.ini's warnings, -Wextra and -Wpedantic included
# The toolchain's own headers are system ones already.
import os

Import("env")  # type: ignore[name-defined]  # noqa: F821, provided by PlatformIO (SCons)


def _third_party_roots(build_env) -> list[str]:
    framework = build_env.PioPlatform().get_package_dir("framework-arduinoststm32")
    roots = [build_env.subst("$PROJECT_LIBDEPS_DIR")]
    if framework:
        roots.append(framework)
    return [os.path.normcase(os.path.abspath(root)) + os.sep for root in roots]


def _is_third_party(path: str, roots: list[str]) -> bool:
    path = os.path.normcase(os.path.abspath(path))
    return any(path.startswith(root) for root in roots)


def _include_dir(build_env, entry) -> str:
    # CPPPATH holds strings (some with $variables) and SCons directory nodes
    return build_env.subst(entry) if isinstance(entry, str) else entry.get_abspath()


def _quiet_third_party(build_env, node):
    roots = _third_party_roots(build_env)
    if _is_third_party(node.srcnode().get_abspath(), roots):
        return build_env.Object(node, CCFLAGS=build_env["CCFLAGS"] + ["-w"])
    system_dirs = []
    for entry in build_env.get("CPPPATH", []):
        include_dir = _include_dir(build_env, entry)
        if _is_third_party(include_dir, roots):
            system_dirs += ["-isystem", include_dir]
    return build_env.Object(node, CCFLAGS=build_env["CCFLAGS"] + system_dirs)


env.AddBuildMiddleware(_quiet_third_party)  # noqa: F821
