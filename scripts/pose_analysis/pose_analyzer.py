#!/usr/bin/env python3
"""
Pose Analysis Core Module
Core functions for analyzing CSV pose logs from the ROS pose_logger node.
"""

import pandas as pd
import numpy as np
from pathlib import Path
from typing import Optional, List, Tuple

class PoseAnalyzer:
    def __init__(self, log_directory: Optional[str] = None):
        """
        Initialize the pose analyzer.
        
        Args:
            log_directory (str, optional): Path to directory containing pose logs
        """
        if log_directory is None:
            # Default to car_logs/pose directory
            self.log_dir = Path(__file__).parent.parent.parent / "car_logs" / "pose"
        else:
            self.log_dir = Path(log_directory)
        
        self.pose_data = None
        self.log_files = []
        
    def load_logs(self, pattern: str = "pose_log_*.csv") -> bool:
        """
        Load all CSV log files matching the pattern.
        
        Args:
            pattern (str): File pattern to match (default: "pose_log_*.csv")
            
        Returns:
            bool: True if logs were loaded successfully
        """
        self.log_files = list(self.log_dir.glob(pattern))
        
        if not self.log_files:
            print(f"No log files found in {self.log_dir}")
            return False
            
        print(f"Found {len(self.log_files)} log files:")
        
        all_data = []
        for log_file in sorted(self.log_files):
            print(f"  - {log_file.name}")
            try:
                # Read CSV, skip header row if it exists
                df = pd.read_csv(log_file)
                if 'timestamp' not in df.columns:
                    # If no header, assign column names
                    df.columns = ['timestamp', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']
                df['log_file'] = log_file.name
                all_data.append(df)
            except Exception as e:
                print(f"    Error reading {log_file.name}: {e}")
        
        if all_data:
            # Filter out empty DataFrames to avoid FutureWarning
            non_empty_data = [df for df in all_data if not df.empty]
            if non_empty_data:
                self.pose_data = pd.concat(non_empty_data, ignore_index=True)
                original_count = len(self.pose_data)
                print(f"Loaded {original_count} pose samples total")
                return True
            else:
                print("All loaded files were empty")
                return False
        return False
    
    def get_position_data(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Get position arrays (x, y, z).
        
        Returns:
            Tuple[np.ndarray, np.ndarray, np.ndarray]: x, y, z position arrays
        """
        if self.pose_data is None:
            raise ValueError("No data loaded. Call load_logs() first.")
        
        return (
            self.pose_data['x'].values,
            self.pose_data['y'].values,
            self.pose_data['z'].values
        )
    
    def get_orientation_data(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """
        Get orientation quaternion arrays (qx, qy, qz, qw).
        
        Returns:
            Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]: qx, qy, qz, qw arrays
        """
        if self.pose_data is None:
            raise ValueError("No data loaded. Call load_logs() first.")
        
        return (
            self.pose_data['qx'].values,
            self.pose_data['qy'].values,
            self.pose_data['qz'].values,
            self.pose_data['qw'].values
        )
    
    def get_timestamps(self) -> np.ndarray:
        """
        Get timestamp array.
        
        Returns:
            np.ndarray: Timestamp array
        """
        if self.pose_data is None:
            raise ValueError("No data loaded. Call load_logs() first.")
        
        return self.pose_data['timestamp'].values
    
    def calculate_distances(self, ignore_z=True) -> np.ndarray:
        """
        Calculate distances between consecutive points.
        
        Returns:
            np.ndarray: Array of distances between consecutive points
        """
        x, y, z = self.get_position_data()
        if ignore_z:
            distances = np.sqrt(np.diff(x)**2 + np.diff(y)**2)
        else:
            distances = np.sqrt(np.diff(x)**2 + np.diff(y)**2 + np.diff(z)**2)
        return distances
    
    def export_position_data(self, filename: str = "position_data.csv", downsample: int = 1) -> str:
        """
        Export position data only to CSV.
        
        Args:
            filename (str): Output filename
            downsample (int): Take every Nth point to reduce file size
            
        Returns:
            str: Path to the exported file
        """
        if self.pose_data is None:
            raise ValueError("No data loaded. Call load_logs() first.")
        
        # Downsample data
        downsampled = self.pose_data[::downsample].copy()
        
        # Export to CSV
        output_path = Path(__file__).parent / filename
        downsampled[['timestamp', 'x', 'y', 'z']].to_csv(output_path, index=False)
        
        return str(output_path)
    
    def get_data_by_logfile(self) -> dict:
        """
        Get pose data grouped by log file.
        
        Returns:
            dict: Dictionary with log file names as keys and DataFrames as values
        """
        if self.pose_data is None:
            raise ValueError("No data loaded. Call load_logs() first.")
        
        return {name: group for name, group in self.pose_data.groupby('log_file')}
    
    def get_position_data_by_logfile(self) -> dict:
        """
        Get position data grouped by log file.
        
        Returns:
            dict: Dictionary with log file names as keys and position tuples (x, y, z) as values
        """
        if self.pose_data is None:
            raise ValueError("No data loaded. Call load_logs() first.")
        
        result = {}
        for log_file, group in self.pose_data.groupby('log_file'):
            result[log_file] = (
                group['x'].values,
                group['y'].values,
                group['z'].values,
                group['timestamp'].values
            )
        return result

def load_pose_data(log_directory: Optional[str] = None, pattern: str = "pose_log_*.csv", 
                  ) -> PoseAnalyzer:
    """
    Convenience function to load pose data.
    
    Args:
        log_directory (str, optional): Path to directory containing pose logs
        pattern (str): File pattern to match
        
    Returns:
        PoseAnalyzer: Initialized analyzer with loaded data
    """
    analyzer = PoseAnalyzer(log_directory)
    if analyzer.load_logs(pattern):
        return analyzer
    else:
        raise ValueError("Failed to load any pose data")
