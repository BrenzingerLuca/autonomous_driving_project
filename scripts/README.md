# Pose Analysis Scripts

This directory contains Python scripts for analyzing pose data logged by the ROS pose_logger node.

## Setup

### 1. Create Conda Environment

Run the setup script to create the "I2ROS" conda environment:

```bash
chmod +x setup_conda_env.sh
./setup_conda_env.sh
```

### 2. Activate Environment

Before running analysis scripts, activate the conda environment:

```bash
conda activate I2ROS
```

## Directory Structure

```
scripts/
├── environment.yml              # Conda environment specification
├── setup_conda_env.sh          # Environment setup script
├── README.md                   # This documentation
└── pose_analysis/              # Modular pose analysis components
    ├── pose_analyzer.py        # Core analysis functions and PoseAnalyzer class
    └── pose_visualization.ipynb # Jupyter notebook for interactive analysis
```