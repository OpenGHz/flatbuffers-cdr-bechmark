# FlatBuffers vs ROS2 CDR Benchmark

Performance comparison of FlatBuffers and ROS2 CDR serialization in Python for robotics data logging.

## Overview

This project benchmarks serialization performance between [FlatBuffers](https://flatbuffers.dev/) and [ROS2 CDR](https://design.ros2.org/articles/generated_interfaces_python.html) when writing and reading robotics data to/from [MCAP](https://mcap.dev/) files. The goal is to identify the optimal serialization strategy for high-frequency sensor data and structured messages in Python-based robotics applications.

## Key Findings

### Read Performance (Decoding)

| Method | Time Ratio | Notes |
|--------|------------|-------|
| ROS2 CDR | **1.00x** (baseline) | C extension deserialization |
| FlatBuffers (structured) | 1.07x - 1.27x | Slower due to Python binding overhead |
| **FlatBuffers (arrays)** | **0.74x** | 26% faster via numpy zero-copy |
| **FlatBuffers (single-channel)** | **0.37x** | Single-channel `ValuesAsNumpy()` |

### Write Performance (Encoding)

| Method | Time Ratio | File Size |
|--------|------------|-----------|
| ROS2 CDR | **1.00x** (baseline) | 2918 KB |
| FlatBuffers (structured) | 1.07x | 3039 KB (+4%) |
| **FlatBuffers (arrays)** | **0.64x** | 2968 KB (+2%) |

> [!NOTE]
> FlatBuffers arrays are **36% faster** for writes and **26% faster** for reads compared to ROS2 CDR. Single-channel access can reach **0.37x** (63% faster). Ideal for high-frequency numerical data (joint states, sensor readings).

## Architecture

The benchmark tests four serialization approaches:

1. **ROS2 CDR (PoseStamped)** - Structured message with CDR encoding
2. **ROS2 CDR (Float32MultiArray)** - Array data with CDR encoding
3. **FlatBuffers (PoseInFrame)** - Structured message with FlatBuffers
4. **FlatBuffers (FloatArray)** - Array data with FlatBuffers

Each approach is tested for:
- **Write performance**: Encoding + MCAP write time
- **Read performance**: MCAP read + decoding time
- **File size**: Storage overhead

## Getting Started

### Prerequisites

Make sure these ROS 2 Python packages are already installed in your ROS 2 environment:

- `rclpy`
- `geometry_msgs`
- `std_msgs`

```bash
pip install -r requirements.txt
```

### Running Benchmarks

**Write benchmark** (encoding + MCAP write):
```bash
python test_write.py
```

**Read benchmark** (MCAP read + decoding):
```bash
python test_read.py
```

Results are printed to console and saved to `data/benchmark_*.txt`.

## Project Structure

```
.
├── test_write.py              # Write/encoding benchmarks
├── test_read.py               # Read/decoding benchmarks
├── docs/
│   ├── benchmark_conclusion.md           # Detailed performance analysis
│   └── data_storage_structures_vs_arrays.md  # Design trade-offs
└── data/                      # Generated MCAP files and results
```

## Recommendations

| Use Case | Recommended Format | Reason |
|----------|-------------------|--------|
| High-frequency numerical data<br>(joint angles, IMU, forces) | **FlatBuffers FloatArray** | 36% faster writes, 26% faster reads via numpy zero-copy |
| Structured messages for visualization | ROS2 CDR or FlatBuffers | Similar performance, choose based on tooling needs |
| Maximum decode performance | **ROS2 CDR** | C extension faster than FlatBuffers Python bindings |

## Why FlatBuffers Arrays Are Faster

FlatBuffers `ValuesAsNumpy()` provides true zero-copy access:
- Returns a numpy view directly over the buffer
- No Python object creation
- No memory copying
- Single function call vs. multiple field accesses

In contrast, FlatBuffers structured messages in Python require:
- vtable lookups for each field
- Python float/int object creation per access
- Multiple function calls for nested structures

This makes ROS2's C extension deserialization faster for structured data in Python.

## Documentation

- [Benchmark Conclusions](docs/benchmark_conclusion.md) - Detailed performance analysis and insights
- [Structures vs Arrays](docs/data_storage_structures_vs_arrays.md) - Design trade-offs for data storage

## Test Environment

- **Dataset**: 50,000 PoseStamped/PoseInFrame messages, 100,000 array messages
- **Python**: 3.10+
- **Platform**: Linux (tested on Ubuntu)
