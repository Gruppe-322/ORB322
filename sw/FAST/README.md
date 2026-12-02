\# FAST – keypoint detection (software reference)



Finds FAST keypoints in an image with OpenCV and writes them to a text file.

The output is the input for the oFAST / rBRIEF golden model and, later, the FPGA.



\## What it does

1\. Loads the image as 8-bit grayscale.

2\. Runs FAST-9 (16-pixel circle, 9 contiguous) with non-maximum suppression.

3\. Removes keypoints closer than `BORDER` pixels to the image edge.

4\. Keeps the `MAX\_KP` keypoints with the highest score.

5\. Sorts them in raster order (y first, then x).

6\. Writes the list and an image with the keypoints drawn.



\## Settings (top of `FAST.cpp`)

\- `FAST\_THR` – FAST threshold. Lower = more keypoints. Default `20`.

\- `MAX\_KP` – maximum number of keypoints (`0` = keep all). Default `500`.

\- `BORDER` – minimum distance to the image edge. Default `31`.

&#x20; Must be at least `15` so the 31×31 patch fits inside the image.



\## Build

Requires MSYS2 (UCRT64) with GCC and OpenCV:

```bash

pacman -S mingw-w64-ucrt-x86\_64-gcc mingw-w64-ucrt-x86\_64-opencv

```

`C:\\msys64\\ucrt64\\bin` must be in `PATH` (at the top).



Compile in PowerShell:

```powershell

g++ FAST.cpp -o FAST.exe -IC:/msys64/ucrt64/include/opencv5 -lopencv\_core -lopencv\_imgproc -lopencv\_imgcodecs -lopencv\_features

```

> Check your OpenCV version with `dir C:\\msys64\\ucrt64\\include\\opencv\*`.

> If the folder is `opencv4`, use `-I.../opencv4` and `-lopencv\_features2d` instead.



\## Run

```powershell

.\\FAST.exe ..\\..\\assets\\<image>.png

```



\## Output

\- `fast\_keypoints.txt` – one line per keypoint, raster order:

&#x20; ```

&#x20; x y score

&#x20; ```

&#x20; Example: `230 80 179`

\- `fast\_result.png` – the image with the keypoints drawn as circles.



`score` is the FAST corner strength (higher = stronger corner), not pixel intensity.

