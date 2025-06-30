#!/bin/bash

echo "Setting up conda environment 'i2ros' for pose analysis..."

# Check if conda is installed
if ! command -v conda &> /dev/null; then
    echo "Conda is not installed. Please install Miniconda or Anaconda first."
    echo "Download from: https://docs.conda.io/en/latest/miniconda.html"
    exit 1
fi

# Navigate to scripts directory
cd "$(dirname "$0")"

# Create conda environment from environment.yml
echo "Creating conda environment from environment.yml..."
conda env create -f environment.yml

# Activate environment and verify installation
echo "Activating environment..."
source $(conda info --base)/etc/profile.d/conda.sh
conda activate i2ros

# Verify installation
echo "Verifying installation..."
python -c "import pandas, numpy, matplotlib, scipy; print('All packages installed successfully!')"

echo ""
echo "Setup complete! To use the analysis tools:"
echo "1. Activate the environment: conda activate i2ros"
echo "2. Run analysis: python analyze_pose_logs.py"
echo ""
echo "Environment setup finished!"
