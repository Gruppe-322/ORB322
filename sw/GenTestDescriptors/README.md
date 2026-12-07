# GenTestDescriptors

Generates ORB descriptors and keypoint coordinates from the images listed in
`gen.cpp` for FPGA testing.

## Requirements

- Windows with MSYS2 UCRT64 GCC (`g++`), OpenCV 4 development libraries, and
  `pkg-config` available in `PATH` (normally `C:\msys64\ucrt64\bin`).
- The repository's `assets/` directory, including `assets/templates/`.

Check that OpenCV is available:

```powershell
pkg-config --modversion opencv4
```

## Compile and run

Run these commands in PowerShell from the repository root, not from
`sw/GenTestDescriptors`, because input and output paths are relative to the
current working directory. Replace the example repository path with your own.

```powershell
cd C:\path\to\ORB322
$opencvCflags = (pkg-config --cflags opencv4) -split '\s+'
$opencvLibs = (pkg-config --libs opencv4) -split '\s+'
New-Item -ItemType Directory -Force data | Out-Null

g++ -std=c++17 @opencvCflags sw\GenTestDescriptors\gen.cpp -o sw\GenTestDescriptors\gen.exe @opencvLibs
.\sw\GenTestDescriptors\gen.exe
```

The program takes no command-line arguments. Change the `templates` map in
`gen.cpp` to change the input images or output names, then recompile.

## Output

For each accepted image, the program writes these files into `data/`, replacing
existing files with the same names:

- `<name>.mem`: one 256-bit ORB descriptor per line as binary text, with each
  byte written most significant bit first.
- `<name>_pt.mem`: one `x y` keypoint coordinate pair per line, in descriptor
  order.

Images with more than 1,024 descriptors are skipped with an `Excluding` message;
existing output files for those images are left in place. Missing or unreadable
images, empty descriptors, or unwritable output files stop the program.
