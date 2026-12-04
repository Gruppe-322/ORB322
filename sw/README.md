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

## `test_orb_dma.cpp`

This is a fixed-input Linux/PetaLinux board demo. It receives 1,024 DMA results, groups them by template, keeps Hamming distances at or below 30, then draws the matches, group centre and inlier bounding rectangle. It uses the query image coordinates supplied by the FPGA; it does not calculate descriptors or rerun software matching.

Each result is five little-endian 32-bit words (20 bytes):

| Byte offset | Field |
|---:|---|
| 0 | Query x coordinate |
| 4 | Query y coordinate |
| 8 | Template ID |
| 12 | Hamming distance |
| 16 | Descriptor index |

Build and run from the repository root on the board. It reads `assets/Nordjyland.png` and the first 1,024 `x y` rows of `data/nordjylland_pt.mem`, then writes `output_dma.png`. These paths, the 1,024-query count and distance cutoff are fixed in the source; there are no command-line options.

```sh
cd /path/to/ORB322
g++ -std=c++17 -O2 -Wall -Wextra $(pkg-config --cflags opencv4) sw/test_orb_dma.cpp -o sw/test_orb_dma $(pkg-config --libs opencv4) -pthread
sudo ./sw/test_orb_dma
```

The prototype requires OpenCV 4, root access to `/dev/mem`, the matching FPGA design and the result buffer at `0x1E800000` already reserved with `no-map`. It assumes this board setup and does not inspect the device tree. It uses the matching DMA at `0x40420000` and metadata/start GPIO at `0x41220000`. Each query is received separately with a 5-second timeout. The query index selects one of the current ROM's 1,024 descriptors; x/y are sent separately as metadata.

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
