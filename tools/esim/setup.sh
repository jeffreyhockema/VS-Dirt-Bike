#!/usr/bin/env bash
# Builds the headless Engine Simulator renderer (tools/esim/.build/render/Release/esrender.exe).
# Engine Simulator is AngeTheGreat's open-source engine-sim (MIT, https://github.com/ange-yaghi/engine-sim), pinned
# below. Only its simulation, synthesizer and script compiler are built (no window, no Boost / SDL): patches/ swaps
# Boost.Filesystem for std::filesystem and adds a hook that captures the synthesizer's output before its auto-leveler.
# Needs git, curl, unzip and Visual Studio's C++ tools with CMake (the script finds VS 2026 / 2022 via vswhere).
set -euo pipefail
cd "$(dirname "$0")"
REV=85f7c3b959a908ed5232ede4f1a4ac7eafe6b630
mkdir -p .build
if [ ! -d .build/engine-sim ]; then
    git clone https://github.com/ange-yaghi/engine-sim.git .build/engine-sim
    git -C .build/engine-sim checkout -q $REV
    git -C .build/engine-sim submodule update --init dependencies/submodules/piranha \
        dependencies/submodules/csv-io dependencies/submodules/simple-2d-constraint-solver
    git -C .build/engine-sim apply "$(pwd -W 2>/dev/null || pwd)/patches/engine-sim.patch"
    git -C .build/engine-sim/dependencies/submodules/piranha apply "$(pwd -W 2>/dev/null || pwd)/patches/piranha.patch"
fi
if [ ! -f .build/wfb/win_flex.exe ]; then      # flex / bison for the script compiler's parser (build tool only)
    curl -sL -o .build/wfb.zip https://github.com/lexxmark/winflexbison/releases/download/v2.5.25/win_flex_bison-2.5.25.zip
    mkdir -p .build/wfb && unzip -q -o .build/wfb.zip -d .build/wfb && rm .build/wfb.zip
fi
VS=$("/c/Program Files (x86)/Microsoft Visual Studio/Installer/vswhere.exe" -latest -requires Microsoft.VisualStudio.Component.VC.CMake.Project -property installationPath | tr -d '\r')
CMAKE="$(cygpath "$VS")/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe"
"$CMAKE" -S . -B .build/render -A x64
"$CMAKE" --build .build/render --config Release
ls -l .build/render/Release/esrender.exe
