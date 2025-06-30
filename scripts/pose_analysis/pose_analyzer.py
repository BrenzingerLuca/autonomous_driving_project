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
        
    def load_logs(self, pattern: str = "pose_log_*.csv", filter_close_points: bool = True, min_distance: float = 0.1) -> bool:
        """
        Load all CSV log files matching the pattern.
        
        Args:
            pattern (str): File pattern to match (default: "pose_log_*.csv")
            filter_close_points (bool): Whether to filter out points too close to predecessors (default: True)
            min_distance (float): Minimum 2D distance required between consecutive points (default: 0.1)
            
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
                
                # Filter close points if requested
                if filter_close_points and len(self.pose_data) > 1:
                    self.pose_data = self._filter_close_points(self.pose_data, min_distance)
                    filtered_count = len(self.pose_data)
                    removed_count = original_count - filtered_count
                    if removed_count > 0:
                        print(f"Filtered out {removed_count} points with distance < {min_distance} units (remaining: {filtered_count})")
                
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
    
    def _filter_close_points(self, data: pd.DataFrame, min_distance: float) -> pd.DataFrame:
        """
        Filter out points that are too close to their predecessors in 2D space.
        
        Args:
            data (pd.DataFrame): Input pose data
            min_distance (float): Minimum 2D distance required between consecutive points
            
        Returns:
            pd.DataFrame: Filtered pose data
        """
        if len(data) <= 1:
            return data
        
        #!!! improve later! now, all points with too short distance to predecessor are removed.
        # improvement: if en entry's predecessor is removed, it get's a new predecessor. the distances
        # need to be recalculated. maybe start at the first entry, and iterate on until the first 
        # successor with enough distance is found. keep this one. then continue.
        
        # Calculate 2D distances between consecutive points
        x_diff = np.diff(data['x'].values)
        y_diff = np.diff(data['y'].values)
        distances = np.sqrt(x_diff**2 + y_diff**2)
        
        # Create mask for points to keep (first point always kept)
        keep_mask = np.ones(len(data), dtype=bool)
        keep_mask[1:] = distances >= min_distance
        
        return data[keep_mask].reset_index(drop=True)

def load_pose_data(log_directory: Optional[str] = None, pattern: str = "pose_log_*.csv", 
                   filter_close_points: bool = True, min_distance: float = 0.1) -> PoseAnalyzer:
    """
    Convenience function to load pose data.
    
    Args:
        log_directory (str, optional): Path to directory containing pose logs
        pattern (str): File pattern to match
        filter_close_points (bool): Whether to filter out points too close to predecessors
        min_distance (float): Minimum 2D distance required between consecutive points
        
    Returns:
        PoseAnalyzer: Initialized analyzer with loaded data
    """
    analyzer = PoseAnalyzer(log_directory)
    if analyzer.load_logs(pattern, filter_close_points, min_distance):
        return analyzer
    else:
        raise ValueError("Failed to load any pose data")
