import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import io
import sys
import os
import glob
from scipy.signal import butter, filtfilt
from typing import Dict, Union, Tuple, Optional
from mpl_toolkits.mplot3d import Axes3D  # For 3D plotting
 
def load_data(data_str=None, file_path=None):
    """
    Load data either from a string or from a file.
    This function is kept for backward compatibility.
    
    Args:
        data_str (str, optional): CSV data as a string.
        file_path (str, optional): Path to CSV file.
        
    Returns:
        pd.DataFrame: Loaded data as DataFrame.
    """
    if data_str:
        return pd.read_csv(io.StringIO(data_str))
    elif file_path:
        return pd.read_csv(file_path)
    else:
        raise ValueError("Either data_str or file_path must be provided")
 
class CSVPlotter:
    """
    A modular class for plotting data from CSV files with different structures.
    
    This class can handle:
    - Multiple CSV files with different structures
    - Various plot types and configurations
    - Signal processing operations like filtering and RMS calculation
    - Single or multiple subplot figures
    - Position and orientation data (x, y, z, roll, pitch, yaw)
    """
    
    def __init__(self, filepath: Optional[str] = None):
        """
        Initialize the CSVPlotter with a filepath to CSV files.
        
        Args:
            filepath (str, optional): Directory path containing CSV files.
        """
        self.filepath: Optional[str] = filepath
        self.data_dict: Dict[str, np.ndarray] = {}  # Store loaded CSV data
        self.processed_data: Dict[str, np.ndarray] = {}  # Store processed data
        self.fig: Optional[plt.Figure] = None
        self.axs: Optional[np.ndarray] = None
    
    def set_filepath(self, filepath: str) -> None:
        """Set the filepath to CSV files."""
        self.filepath = filepath
        
    def load_csv(self, filename: str, header: Optional[int] = None,
                 transpose: bool = False, data_id: Optional[str] = None) -> np.ndarray:
        """
        Load a CSV file and store its data.
        
        Args:
            filename (str): Name of the CSV file.
            header (int, optional): Row to use as column names.
            transpose (bool): Whether to transpose the data matrix.
            data_id (str, optional): Identifier for the loaded data. If None,
                                    uses the filename without extension.
                                    
        Returns:
            np.ndarray: The loaded data.
        """
        if self.filepath is None:
            raise ValueError("Filepath not set. Use set_filepath() first.")
            
        full_path = os.path.join(self.filepath, filename)
        data = pd.read_csv(full_path, header=header).to_numpy()
        
        if transpose:
            data = data.T
            
        if data_id is None:
            data_id = os.path.splitext(filename)[0]
            
        self.data_dict[data_id] = data
        return data
    
    def load_multiple_csv(self, file_pattern: str = "*.csv", header: Optional[int] = None,
                         transpose: bool = False) -> Dict[str, np.ndarray]:
        """
        Load multiple CSV files matching a pattern.
        
        Args:
            file_pattern (str): Pattern to match filenames (e.g., "channel*.csv").
            header (int, optional): Row to use as column names.
            transpose (bool): Whether to transpose the data matrices.
            
        Returns:
            Dict[str, np.ndarray]: Dictionary of loaded data.
        """
        if self.filepath is None:
            raise ValueError("Filepath not set. Use set_filepath() first.")
            
        file_paths = glob.glob(os.path.join(self.filepath, file_pattern))
        
        for file_path in file_paths:
            filename = os.path.basename(file_path)
            data_id = os.path.splitext(filename)[0]
            self.load_csv(filename, header, transpose, data_id)
            
        return self.data_dict
    
    def load_data_from_string(self, data_str: str, data_id: str = "data") -> pd.DataFrame:
        """
        Load data from a string and store it.
        
        Args:
            data_str (str): CSV data as a string.
            data_id (str): Identifier for the loaded data.
            
        Returns:
            pd.DataFrame: The loaded data as a DataFrame.
        """
        df = pd.read_csv(io.StringIO(data_str))
        self.data_dict[data_id] = df.to_numpy()
        return df
    
    def get_data(self, data_id: str) -> np.ndarray:
        """Get loaded data by ID."""
        return self.data_dict.get(data_id)
    
    def flatten_data(self, data_id: str, order: str = 'C') -> np.ndarray:
        """
        Flatten 2D data into 1D array.
        
        Args:
            data_id (str): Identifier for the data to flatten.
            order (str): 'C' for row-major, 'F' for column-major.
            
        Returns:
            np.ndarray: Flattened 1D array.
        """
        if data_id not in self.data_dict:
            raise ValueError(f"Data with ID '{data_id}' not found.")
            
        flattened = self.data_dict[data_id].flatten(order=order)
        self.processed_data[f"{data_id}_flattened"] = flattened
        return flattened
        
    
    def create_time_array(self, length: int, sampling_interval: float) -> np.ndarray:
        """
        Create time array for plotting.
        
        Args:
            length (int): Length of the time array.
            sampling_interval (float): Time between samples.
            
        Returns:
            np.ndarray: Time array.
        """
        return np.arange(0, length * sampling_interval, sampling_interval)
    
    def create_figure(self, n_subplots: int, figsize: Tuple[int, int] = (12, 12),
                    sharex: bool = True) -> Tuple[plt.Figure, np.ndarray]:
        """
        Create a figure with subplots.
        
        Args:
            n_subplots (int): Number of subplots.
            figsize (tuple): Figure size (width, height).
            sharex (bool): Whether to share x-axis.
            
        Returns:
            tuple: (figure, axes array)
        """
        fig, axs = plt.subplots(n_subplots, 1, figsize=figsize, sharex=sharex)
        
        # Convert to array if there's only one subplot
        if n_subplots == 1:
            axs = np.array([axs])
            
        self.fig = fig
        self.axs = axs
        return fig, axs
    
    def plot_data(self, data_id: str, subplot_idx: int = 0, color: str = "blue",
                 label: Optional[str] = None, title: Optional[str] = None,
                 xlabel: str = "Time (s)", ylabel: str = "Values",
                 time_array: np.ndarray = None,
                 sampling_interval: float = 0.0001, grid: bool = True):
        """
        Plot data on a specific subplot.
        
        Args:
            data_id (str): Identifier for the data to plot.
            subplot_idx (int): Index of the subplot.
            color (str): Line color.
            label (str, optional): Line label.
            title (str, optional): Plot title.
            xlabel (str): X-axis label.
            ylabel (str): Y-axis label.
            time_array (np.ndarray, optional): Time array for x-axis.
            sampling_interval (float): Time interval between samples.
            grid (bool): Whether to show grid.
        """
        if self.fig is None or self.axs is None:
            raise ValueError("Create figure first using create_figure().")
            
        if subplot_idx >= len(self.axs):
            raise ValueError(f"Subplot index {subplot_idx} out of range (0-{len(self.axs)-1}).")
            
        # Get data to plot
        if data_id in self.data_dict:
            data = self.data_dict[data_id]
        elif data_id in self.processed_data:
            data = self.processed_data[data_id]
        else:
            raise ValueError(f"Data with ID '{data_id}' not found.")
            
        # Handle 2D data by flattening
        if data.ndim > 1 and data.shape[0] > 1:
            data = data.flatten()
    
        # Create time array if not provided
        if time_array is None:
            print("time None")
            time_array = self.create_time_array(len(data), sampling_interval)
        #print(data_id)
        #print(len(data))
        #print(time_array)
 
        # Adjust time array length if necessary
        if data.ndim > 1 and data.shape[0] == 1:
            time_array = time_array[:data.shape[1]]
            self.axs[subplot_idx].plot(time_array, data[0], color=color, label=label)
        else:
            time_array = time_array[:data.shape[0]]
            self.axs[subplot_idx].plot(time_array, data, color=color, label=label)
      
        # Set plot attributes
        if title:
            self.axs[subplot_idx].set_title(title)
        self.axs[subplot_idx].set_xlabel(xlabel)
        self.axs[subplot_idx].set_ylabel(ylabel)
        if label:
            self.axs[subplot_idx].legend(loc='upper right')
        if grid:
            self.axs[subplot_idx].grid(True)
            
    def create_3d_figure(self, figsize: Tuple[int, int] = (10, 8)) -> Tuple[plt.Figure, plt.Axes]:
        """
        Create a figure for 3D plotting.
        
        Args:
            figsize (tuple): Figure size (width, height).
            
        Returns:
            tuple: (figure, axis)
        """
        fig = plt.figure(figsize=figsize)
        ax = fig.add_subplot(111, projection='3d')
        
        self.fig = fig
        self.axs = np.array([ax])
        
        return fig, ax
    
    def plot_3d_position(self, data_id: str, x_col: int = 1, y_col: int = 2, z_col: int = 3,
                       title: str = "3D Position", color: str = "blue",
                       show_start_end: bool = True, start_color: str = "green",
                       end_color: str = "red", marker_size: int = 80):
        """
        Plot 3D position data.
        
        Args:
            data_id (str): Identifier for the data to plot.
            x_col (int): Column index for x values.
            y_col (int): Column index for y values.
            z_col (int): Column index for z values.
            title (str): Plot title.
            color (str): Line color.
            show_start_end (bool): Whether to highlight start and end points.
            start_color (str): Color for the start point.
            end_color (str): Color for the end point.
            marker_size (int): Size of start/end markers.
        """
        if self.fig is None or self.axs is None:
            self.create_3d_figure()
            
        # Ensure the current plot is 3D
        if not hasattr(self.axs[0], 'zaxis'):
            raise ValueError("Current figure is not 3D. Create a 3D figure first.")
            
        # Get data to plot
        if data_id in self.data_dict:
            data = self.data_dict[data_id]
        else:
            raise ValueError(f"Data with ID '{data_id}' not found.")
        
        # Extract x, y, z values
        x_values = data[:, x_col]
        y_values = data[:, y_col]
        z_values = data[:, z_col]
        
        # Plot 3D line
        self.axs[0].plot(x_values, y_values, z_values, color=color, label='Position')
        
        # Show start and end points
        if show_start_end:
            self.axs[0].scatter(x_values[0], y_values[0], z_values[0],
                               color=start_color, s=marker_size, label='Start')
            self.axs[0].scatter(x_values[-1], y_values[-1], z_values[-1],
                               color=end_color, s=marker_size, label='End')
            
        # Set labels and title
        self.axs[0].set_xlabel('X')
        self.axs[0].set_ylabel('Y')
        self.axs[0].set_zlabel('Z')
        self.axs[0].set_title(title)
        self.axs[0].legend()
        
    def plot_position_orientation(self, data_id: str, time_col: int = 0,
                                x_col: int = 1, y_col: int = 2, z_col: int = 3,
                                aio_01_col: int = 7,
                                subplot_layout: Tuple[int, int] = (2, 1),
                                figsize: Tuple[int, int] = (12, 10)):
        """
        Create a comprehensive plot of position and orientation data.
        
        Args:
            data_id (str): Identifier for the data to plot.
            time_col (int): Column index for timestamp.
            x_col (int): Column index for x values.
            y_col (int): Column index for y values.
            z_col (int): Column index for z values.
            roll_col (int): Column index for roll values.
            pitch_col (int): Column index for pitch values.
            yaw_col (int): Column index for yaw values.
            subplot_layout (tuple): Layout of subplots (rows, cols).
            figsize (tuple): Figure size (width, height).
        """
        # Get data to plot
        if data_id not in self.data_dict:
            raise ValueError(f"Data with ID '{data_id}' not found.")
            
        data = self.data_dict[data_id]
        
        # Extract data columns
        timestamps = np.array(data[1:, time_col]).astype(float)
        #print(timestamps)
        x_values = np.array(data[1:, x_col]).astype(float)
        y_values = np.array(data[1:, y_col]).astype(float)
        z_values = np.array(data[1:, z_col]).astype(float)
        aio_01 = np.array(data[1:, aio_01_col]).astype(float)
        #print(type(timestamps[0]))
        # Create normalized time array (seconds from start)
        time_seconds = timestamps - timestamps[0]
        time_seconds = np.round(time_seconds,2)
        
        
        # Create figure with subplots
        fig = plt.figure(figsize=figsize)
        
        # Position subplot
        ax1 = fig.add_subplot(subplot_layout[0], subplot_layout[1], 1)
        ax1.plot(time_seconds, x_values, 'r-', label='X')
        ax1.plot(time_seconds, y_values, 'g-', label='Y')
        ax1.plot(time_seconds, z_values, 'b-', label='Z')
        ax1.set_xlabel('Time (s)')
        ax1.set_ylabel('Position')
        ax1.set_title('Position Data')
        ax1.grid(True)
        ax1.legend()
        
        # Orientation subplot
        ax2 = fig.add_subplot(subplot_layout[0], subplot_layout[1], 2)
        ax2.plot(time_seconds, aio_01, 'r-', label='aio_01')
        ax2.set_xlabel('Time (s)')
        ax2.set_ylabel('I/O')
        ax2.set_title('Aio_01')
        ax2.grid(True)
        ax2.legend()
        
        # Update instance variables
        self.fig = fig
        self.axs = np.array([ax1, ax2])
        
        plt.tight_layout()
        
    def finalize_plot(self, tight_layout: bool = True, show: bool = True,
                     save_path: Optional[str] = None):
        """
        Finalize and display the plot.
        
        Args:
            tight_layout (bool): Whether to apply tight layout.
            show (bool): Whether to show the plot.
            save_path (str, optional): Path to save the figure.
        """
        if self.fig is None:
            raise ValueError("Create figure first using create_figure().")
            
        if tight_layout:
            plt.tight_layout()
            
        if save_path:
            self.fig.savefig(save_path, dpi=300, bbox_inches='tight')
            
        if show:
            plt.show()
    
    def clear(self):
        """Clear loaded and processed data."""
        self.data_dict = {}
        self.processed_data = {}
        
        if self.fig:
            plt.close(self.fig)
            self.fig = None
            self.axs = None
 
def main():
    """
    Example usage of the CSVPlotter class for position and orientation data.
    """
    # Example data
    example_data = """timestamp,x_value,y_value,z_value,roll_value,pitch_value,yaw_value
1747128548.7267873,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128548.7798276,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128548.8309176,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128548.8797166,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128548.9319193,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128548.983806,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128549.0348797,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128549.0883176,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128549.1404452,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128549.1951115,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128549.2444715,-1.2,0.0,1210.0,0.0,0.1,0.2
1747128549.2975202,-1.2,0.0,1210.0,0.0,0.1,0.2"""
    
    # Create plotter instance
    plotter = CSVPlotter()
    
    # Load data from string
    plotter.load_data_from_string(example_data, data_id="position_data")
    
    # Plot position and orientation
    plotter.plot_position_orientation("position_data")
    plotter.finalize_plot()
    
    # Create 3D position plot
    plotter.create_3d_figure()
    plotter.plot_3d_position("position_data")
    plotter.finalize_plot()
    
    # Create separate subplots
    plotter.create_figure(n_subplots=4, figsize=(12, 14))
    
    # Get data array
    data = plotter.get_data("position_data")
    time_seconds = data[:, 0] - data[0, 0]  # Convert to seconds from start
    
    # Plot each component on its own subplot
    column_names = ["timestamp", "x_value", "y_value", "z_value",
                   "aio_01"]
    
    for i in range(1, 4):  # Skip timestamp (column 0)
        plotter.plot_data("position_data", subplot_idx=i-1,
                         color=["r", "g", "b", "m"][i-1],
                         label=column_names[i],
                         title=f"{column_names[i]} over Time",
                         time_array=time_seconds)
        
    plotter.finalize_plot()
    
 
if __name__ == "__main__":
    # If arguments are provided, use them
    if len(sys.argv) > 1:
        file_path = sys.argv[1]
        
        # Create plotter instance
        plotter = CSVPlotter()
        plotter.set_filepath(os.path.dirname(file_path))
        plotter.load_csv("pose_data.csv", data_id="data_pose")
        
        # Plot position and orientation
        plotter.plot_position_orientation("data_pose")
        plotter.finalize_plot()
 
        plotter.load_csv('channel1.csv', header=None, transpose=True, data_id='ch1')
        
                
        # Plot position and orientation
        plotter.plot_position_orientation("data_pose")
        plotter.finalize_plot()
        
        # Process and plot channel 1
        ch1_flattened = plotter.flatten_data('ch1')
        plotter.plot_data(
            'ch1_flattened',
            subplot_idx=0,
            color='red',
            title='Channel1: Cella di carico',
            ylabel='Valori[g]',
            sampling_interval=0.0001  # 0.1ms / 1000
        )
        
        # Show the plot
        plotter.finalize_plot()
 
    else:
        main()
 