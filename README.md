# SHENRON: Scalable, High Fidelity, and Efficient Radar Simulation

![SHENRON Logo](shenron_logo.png)

Welcome to SHENRON, a powerful radar simulation tool that converts LiDAR data into FMCW radar data. This tool allows you to simulate radar sensor data based on the input LiDAR point clouds and semantic labels. Our simulator provides accurate and efficient radar data generation, making it ideal for various applications in the field of autonomous driving, robotics, and radar research.

## Table of Contents

- [Introduction](#introduction)
- [Getting Started](#getting-started)
- [Requirements](#requirements)
- [Usage](#usage)
- [Input](#input)
- [How SHENRON Works](#how-shenron-works)
- [Visualization](#visualization)
- [Contributing](#contributing)
- [License](#license)

## Introduction

SHENRON, short for Scalable, High Fidelity, and Efficient Radar Simulation, is a radar simulation tool designed to eliminate the need for high-quality meshes and generate large-scale radar data only using sparse lidar point clouds. 

Key features of SHENRON:

- **Conversion of LiDAR to Radar Data**: SHENRON enables the transformation of LiDAR point clouds with semantic labels into corresponding FMCW radar data, mimicking the radar sensing process.

- **User-Friendly GUI**: Our simulator comes with a user-friendly graphical interface powered by Dash. This GUI lets you easily specify input/output folders, configure the simulator settings, and visualize the generated radar outputs.

- **Scalable and Efficient**: SHENRON is designed to be scalable and computationally efficient, making it suitable for large-scale radar data generation tasks.

## Getting Started

To get started with SHENRON, follow these steps:

1. Clone the repository to your local machine.

2. Ensure you have all the [requirements](#requirements) installed.

3. Download sample lidar semantic files from [here](https://drive.google.com/drive/folders/19bBFMlY_q6nIsGknGTxXy9n-wqdIeNya?usp=sharing).

4. Run the simulator by executing the following command in the terminal:

```bash
python3 main.py
```

4. This will open the Dash-based app in your browser, where you can start using SHENRON.

## Requirements

Before running SHENRON, ensure you have the following requirements installed:

- Python 3.x
- Dash
- NumPy
- Matplotlib

## Usage

1. Launch SHENRON by running `python3 main.py` in your terminal.

2. The Dash app will open in your browser. Use the GUI to specify the input and output folders for LiDAR and radar data.

3. Load the base configuration.

4. Configure the simulator settings, such as boundaries and reflection models.

5. Click the "Simulate" button to start the radar data generation process.

6. Once the simulation is complete, you can visualize the generated radar data using the GUI.

## Input

1. The input file type supported for lidar point cloud files is `.npy`.

2. The point cloud should be of size `Nx4` where `N` is the number of points and the columns are `(x-axis, y-axis, z-axis, semantic label)`

## How SHENRON Works

SHENRON operates by converting LiDAR data into FMCW radar data. The process involves the following steps:

1. **LiDAR Data Preprocessing**: SHENRON takes LiDAR point clouds and semantic labels as input. The semantic labels can be obtained from camera data using the methods described in our paper.

2. **Radar Data Generation**: Based on the LiDAR input, SHENRON simulates the radar sensor model, considering various radar parameters such as frequency, bandwidth, frame and chirp timing. The simulator uses accurate reflection profiles of objects based on their material to produce realistic radar data.

3. **Visualization**: The simulator provides visualizations of the generated radar data, allowing users to analyze and validate the results.

## Visualization

![SHENRON Dashboard](shenron_dashboard.png)

The SHENRON dashboard provides an intuitive interface to interact with the simulator and visualize the radar data. The dashboard allows you to:

- Set input/output directories.
- Adjust simulator and radar parameters.
- Visualize the input LiDAR point clouds.
- Visualize the generated radar data.
- Analyze and compare radar data with LiDAR for cross-validation.

## Contributing

We welcome contributions to SHENRON. If you find any issues or have ideas for improvements, please submit a pull request or open an issue on GitHub.

## License

SHENRON is released under the [MIT License](LICENSE).

---

**Note**: The SHENRON simulator is a powerful tool for enhancing radar perception capabilities in various domains. We are continuously working on improving and expanding its functionality. In future versions, we plan to include the code to automatically obtain semantic labels from camera data, making the simulator even more versatile. Stay tuned for updates and new releases!
