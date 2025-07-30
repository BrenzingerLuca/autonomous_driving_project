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

## Components

### Pose Analysis
- **pose_analyzer.py**: Core functions for analyzing logged pose data
- **pose_visualization.ipynb**: Interactive Jupyter notebook for pose data visualization and analysis

### Traffic Light Detector
- **yolo_train.ipynb**: Complete pipeline for training YOLOv8 models on traffic light detection, including data preprocessing, augmentation, training, and performance evaluation

## Directory Structure

```
scripts/
├── environment.yml              # Conda environment specification
├── setup_conda_env.sh          # Environment setup script
├── README.md                   # This documentation
├── pose_analysis/              # Modular pose analysis components
│   ├── pose_analyzer.py        # Core analysis functions and PoseAnalyzer class
│   └── pose_visualization.ipynb # Jupyter notebook for interactive analysis
└── traffic_light_detector/     # YOLOv8 traffic light detection training
    ├── yolo_train.ipynb        # Jupyter notebook for model training and evaluation
    ├── dataset.yaml            # YOLO dataset configuration
    ├── yolov8n.pt             # Pre-trained YOLOv8 nano model
    ├── yolo11n.pt             # Pre-trained YOLO11 nano model
    └── runs/                   # Training results and model weights
```