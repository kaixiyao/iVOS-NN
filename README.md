## iVOS-NN

An Efficient HBM-FPGA Accelerator for Incremental Map Construction and Nearest Neighbor Search in Large-Scale Point Clouds (for Vitis HLS)

## Overview

iVOS-NN is a high-performance accelerator design for nearest neighbor search and incremental map construction in large-scale point clouds. It uses persistent on-chip state, a shared spatial-block layout, weighted candidate scanning, and a search-driven append path. The project is implemented using Vitis HLS 2024.2 and consists of HLS source code, a CSIM testbench, and host-side code for FPGA execution.

## Environment Setup

Since iVOS-NN uses Vitis HLS 2024.2, first source the environment:

```bash
source /tools/Xilinx/Vitis/2024.2/settings64.sh
```

Set unlimited stack size:

```bash
ulimit -s unlimited
```

Make sure you have sufficient memory and system resources. The XRT runtime and XCU50 platform files are also required for FPGA execution.

## Project Structure

- **src/**  
  Contains the core HLS C/C++ source code, the `main.cpp` testbench, and the Tcl flow script.

- **hlsKernel/**  
  Contains the HBM link configuration, Makefile, and script for converting generated `.xo` kernel files to `.xclbin` format.

- **host/**  
  Contains the host-side code to load the `.xclbin` file and run the accelerator.

## On-Board Evaluation with the Prebuilt Bitstream

The release includes the prebuilt [Alveo U50 bitstream](map_hw_kernel.xclbin) and the [host application source](src/host.cpp) used for on-board evaluation. To run the provided bitstream, set the dataset paths in `src/host.cpp` and run the following commands from the repository root. The run script builds the host application.

```bash
mkdir -p hlsKernel/output
cp map_hw_kernel.xclbin hlsKernel/output/
cd host
./run_host.sh
```

## Build and Run Instructions

1. Navigate to the core source directory:

```bash
cd src
```

2. Run C simulation, synthesis, RTL co-simulation, and export the `.xo` kernel:

```bash
vitis-run --mode hls --tcl run_hls.tcl
```

3. Create the `.xclbin` file for FPGA deployment:

```bash
cd ../hlsKernel
./xo_xclbin.sh
```

4. Compile and run the host program:

```bash
cd ../host
./run_host.sh
```

One invocation writes four kernel timings and two accuracy checks to **host/run.log**, in this order:

1. Initial build with the reference points.
2. Search only, followed by accuracy against brute-force search.
3. Rebuild using the same reference points on the same device.
4. Search and append with the same queries, followed by accuracy against the same reference.

The kernel timers cover launch through completion. Host transfers, query preparation and accuracy checks are outside the timers. Update the dataset paths in **src/main.cpp** and **src/host.cpp** to match your data installation.

## Notes

- The HLS Tcl flow runs CSIM, C synthesis, RTL co-simulation, and `.xo` export in one command.
- The host application uses XRT to load the .xclbin, manage data transfers between the host and the FPGA over PCIe, and launch the accelerator kernel.
## Contact

For questions or issues, please contact the project maintainer.

## Kernel modes

| Mode | Operation |
|---|---|
| 0 | First build after FPGA image initialization. A nonzero query count also runs search and append. |
| 1 | Search and append. |
| 2 | Clear map metadata and rebuild from the supplied reference points. |
| 3 | Search only. |

Supply the same grid and HBM buffers for searches of a given map. After a rebuild,
pass the new grid to following searches. Clearing map metadata leaves old HBM point
bytes inaccessible. The first build assumes freshly initialized device state.

Set IVOS_MODE_TEST=1 to exercise repeated rebuild, search-only and search-and-append
on the same instance in the existing HLS testbench.
