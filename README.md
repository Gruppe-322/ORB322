# ORB322 – ORB on FPGA

Implementation of ORB (Oriented FAST and Rotated BRIEF) on a **ZedBoard (Zynq-7000, chipname xc7z020clg484-1)**.
Software with openCV is used as a reference model, and the hardware is written in VHDL using the program Vivado 2026.2.

---

## File structure

```
ORB322/
├── README.md
├── tools/                     E.g. ImageMosaicGenerator 
├── .gitignore                 Keeps build/ and Vivado log files out of Git
├── test/                      Tests that are relevant for the project
└── assets/                    Test images
    └── templates/             Test reference images
├── sw/                        Software – reference models
│   └── hdmi/                  HDMI board programs (show a picture on the screen)
└── hw/                        Hardware (Vivado)
    ├── create_project.tcl     Creates the Vivado project from the files below
    ├── shared_sources/        VHDL design files (.vhd)
    ├── shared_sims/           Testbenches and test data (.vhd, .txt)
    ├── shared_constraints/    Pin and timing constraints (.xdc)
    ├── shared_bd/             Block designs exported as .tcl
    ├── hdmi/                  HDMI output: VHDL, testbenches, pins, hdmi_out.tcl
    │                          (see hw/hdmi/README.md)
    └── build/                 Generated Vivado project (NOT in Git)
```

**Rule of thumb:** everything in the `shared_` folders is our code and lives in Git.
Everything in `build/` is generated and can be deleted at any time.

---

## Getting started with Vivado

### Requirements
- Vivado – **use version 2026.2** (sometimes block designs won't work across versions).
- The repository cloned locally.

### Create the project
1. Open Vivado. Do not create or open a project. 
2. Open the **Tcl Console** at the bottom (or *Window → Tcl Console*).
3. Run the script with your own path. Use `/`, also on Windows:
   ```tcl
   source C:/path/to/ORB322/hw/create_project.tcl
   ```
4. The project is created in `hw/build/` with all files added.

Next time, simply open `hw/build/orb_fpga.xpr`.

### After `git pull`
Run the `source` command again to get a fresh project including any new files.

The build folder is local, and is ignored when pushing changes to the repository. However, all files (sources, simulations, constraints and block diagrams) will be shared. 
---

## Collaboration rules

- When creating a new source or similar place the new files in the `shared_` folders, not in `build/` unless its not ment sharing.
  When creating a file in Vivado (*Add Sources → Create File*), change **File location** from
  `<Local to Project>` to the correct folder:
  - Design sources → `hw/shared_sources`
  - Simulation sources → `hw/shared_sims`
  - Constraints → `hw/shared_constraints`
- When adding existing files, uncheck **"Copy sources into project"**.
- **Check before committing:** are there any files in `hw/build/orb_fpga.srcs/`? If so, they were created in the wrong place and must be moved.
- Don't commit `build/`, if even possible a mistake has been made.

### Block designs
When a block design has been changed, it must be exported before committing. With the block design open, run in the Tcl Console:
```tcl
write_bd_tcl -force C:/path/to/ORB322/hw/shared_bd/<name>.tcl
```
The script automatically rebuilds it the next time `create_project.tcl` is run.

---

