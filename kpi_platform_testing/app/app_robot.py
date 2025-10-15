import yaml
import os
import time
import sys
from datetime import datetime
from src.RobotConnection import RobotConnection
from library.plotting import CSVPlotter

def load_config(config_file):
    """Load robot configuration from YAML file."""
    try:
        with open(config_file, 'r') as file:
            config = yaml.safe_load(file)
            print(f"[INFO] Loaded configuration from {config_file}")
            return config
    except Exception as e:
        print(f"[ERROR] Failed to load configuration: {e}")
        exit(1)

def main():
    # If command line argument is provided, use it as settings file path
    if len(sys.argv) > 1:
        script_dir = sys.argv[1]
    
    else:
        # Load configuration from YAML file
        script_dir = '/home/omnigrasp/Scrivania/HARTU/KPI/kpi_platform_testing/settings'
    
    config_path = os.path.join(script_dir, 'robot_settings.yaml')
    config = load_config(config_path)
    
    # Get the configured delay from YAML
    delay = config['sampling']['fixed_delay']
    duration = config['sampling']['collection_duration']
    
    # Generate output filename with timestamp
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_dir = config['data']['output_directory']
    
    # Create output directory if it doesn't exist
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)
        
    output_file = os.path.join(output_dir, f"pose_data_{timestamp}.csv")
    
    # Initialize robot connection with configuration values
    robot = RobotConnection(
        ip=config['robot']['ip_address'],
        auth_port=config['robot']['auth_port'],
        tcp_port=config['robot']['tcp_port'],
        ssl_cert=config['robot']['ssl_cert'],
        username=config['auth']['username'],
        password=config['auth']['password']
    )
    
    try:
        # Connect to the robot
        robot.authenticate()
        robot.connect()
        robot.start_receiver()
        
        # Wait for connection to stabilize
        time.sleep(0.5)
        
        # Collect pose data with fixed delay
        print(f"[INFO] Starting data collection with delay={delay}s for {duration}s")
        robot.collect_pose_data(
            duration=duration,
            delay=delay,
            output_file=output_file
        )
        
        print(f"[INFO] Data collection completed. Results saved to {output_file}")
    
    finally:
        # Cleanup
        if robot.client_socket:
            robot.close()
            # Create plotter instance
            plotter = CSVPlotter()
            plotter.set_filepath(os.path.dirname(config['data']['output_directory']))
            plotter.load_csv("pose_data_20250513_112907.csv", data_id="data_pose")
            
            # Plot position and orientation
            plotter.plot_position_orientation("data_pose")
            plotter.finalize_plot()

if __name__ == "__main__":
    main()