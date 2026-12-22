"""Builds and runs the control tests, and compile-checks src/main.cpp. Uses g++ if there is one, else Visual Studio."""
import os
import shutil
import subprocess
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
TEST, MAIN = os.path.join(HERE, "control_test.cpp"), os.path.join(HERE, "..", "src", "main.cpp")
INC, STUB = os.path.join(HERE, "..", "include"), os.path.join(HERE, "pros_stub")

with tempfile.TemporaryDirectory() as out:
    exe = os.path.join(out, "control_test.exe")
    if shutil.which("g++"):
        subprocess.run(["g++", "-std=c++20", "-Wall", "-Wextra", "-Werror", TEST, "-o", exe], check=True)
        subprocess.run(["g++", "-std=c++20", "-Wall", "-Wextra", "-Werror", "-fsyntax-only", f"-I{INC}", f"-I{STUB}", MAIN], check=True)
    else:
        where = os.path.join(os.environ["ProgramFiles(x86)"], "Microsoft Visual Studio", "Installer", "vswhere.exe")
        vs = subprocess.run([where, "-products", "*", "-latest", "-property", "installationPath"], capture_output=True, text=True, check=True).stdout.strip()
        env = os.path.join(vs, "VC", "Auxiliary", "Build", "vcvars64.bat")
        cl = "cl /nologo /std:c++20 /EHsc /W4 /WX /utf-8"
        bat = os.path.join(out, "build.bat")
        with open(bat, "w") as f:
            f.write(f'@call "{env}" >nul 2>nul\n@{cl} "{TEST}" /Fe:"{exe}" || exit /b 1\n@{cl} /Zs /I"{INC}" /I"{STUB}" "{MAIN}" || exit /b 1\n')
        subprocess.run(["cmd", "/c", bat], cwd=out, check=True)
    subprocess.run([exe], check=True)
print("src/main.cpp compiles against the PROS stub")
