# Software build and run instructions

## Requirements

- Windows with MSYS2 UCRT64 GCC (`g++`) available in PowerShell.
- OpenCV 4 development libraries and `pkg-config` available; `pkg-config --modversion opencv4` should print the installed version.

## Working directory

Run the commands below from the repository root. The programs use paths such as `assets/...` and `data/...` relative to the current working directory.

```powershell
cd C:\path\to\ORB322
$opencvCflags = (pkg-config --cflags opencv4) -split '\s+'
$opencvLibs = (pkg-config --libs opencv4) -split '\s+'
```

## `test_orb.cpp`

Compile and run the ORB template matcher. It reads images from `assets/` and writes `output.png` in the repository root.

```powershell
g++ -std=c++17 @opencvCflags sw\test_orb.cpp -o sw\test_orb.exe @opencvLibs
.\sw\test_orb.exe
```

## `GenTestDescriptors\gen.cpp`

Compile and run the descriptor generator. It reads images from `assets/` and writes descriptor and keypoint files into `data/`.

```powershell
g++ -std=c++17 @opencvCflags sw\GenTestDescriptors\gen.cpp -o sw\GenTestDescriptors\gen.exe @opencvLibs
.\sw\GenTestDescriptors\gen.exe
```

## `FAST\FAST.cpp`

Compile and run FAST keypoint detection. Pass an input image path relative to the repository root. The output files are written to the current directory.

```powershell
g++ -std=c++17 @opencvCflags sw\FAST\FAST.cpp -o sw\FAST\FAST.exe @opencvLibs
.\sw\FAST\FAST.exe assets\Nordjyland.png
```

## Instructions for AI contributors

When adding or changing software under `sw/` or one of its subdirectories, create or update a `README.md` in the affected software directory. Document its dependencies, the exact directory to `cd` into, and working compile and run commands, including any required input arguments and output locations. Keep these instructions aligned with the actual source and project structure.
