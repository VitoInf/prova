# AISA Platform Testing

## Overview
AISA Platform Testing is a comprehensive testing suite designed to interface with Digilent hardware and robotic systems. This project enables data acquisition, synchronization, and analysis through a set of specialized applications.

The platform provides:
- Integration with Digilent measurement devices
- Robot control and communication capabilities
- Data synchronization between different hardware components
- Data visualization and analysis tools

## Project Structure

The project is organized as follows:

```
hartu_platform_testing/
├── app/                        # Main applications
│   ├── app_digilent.py         # Digilent device interface application
│   ├── app_robot.py            # Robot control application
│   ├── app_sincronization.py   # Data synchronization application
│   └── __init__.py
├── file/                       # Data storage and configuration files
│   ├── csv_saved/              # CSV output files
│   │   ├── channel1.csv
│   │   ├── channel2.csv
│   │   ├── channel_capacitance.csv
│   │   └── pose_data.csv
│   └── robot_file/             # Robot configuration files
│       └── lio-p-rob-com.pem   # Robot communication certificate
├── library/                    # Library modules
│   ├── plotting.py             # Data visualization utilities
│   └── WF_SDK/                 # Digilent WaveForms SDK
│       ├── device.py
│       ├── dmm.py
│       ├── scope.py
│       ├── supplies.py
│       └── ...
├── settings/                   # Configuration settings
│   ├── digilent_settings.yaml  # Digilent device settings
│   └── robot_settings.yaml     # Robot configuration settings
├── src/                        # Source code modules
│   ├── DigilentData.py         # Digilent data handling
│   ├── RobotConnection.py      # Robot connection management
│   └── __init__.py
└── setup.py                    # Package setup file
```

## Configuration

### Digilent Settings

The `settings/digilent_settings.yaml` file contains configuration for Digilent measurement devices. Modify this file to adjust:

- Hardware settings (shunt resistance, input parameters)
- Waveform generator settings
- Acquisition parameters (sampling frequency, buffer size)
- Output paths for saving data

Actual configuration:

```yaml
# Digilent Data Acquisition Settings
# Hardware Settings
hardware:
  shunt_resistance: 500000.0  # 1e6/2 ohms
  rms_input: 2.12132          # 3/sqrt(2)
  input_wavegen:
    active: True
    channel: 1                # channel 1 SET -1 to disable input wave 
    frequency: 1e03           # 1000hz
    amplitude: 3              # V
    offset: 0

# Acquisition Parameters
acquisition:
  samples_per_second: 100
  recording_time_seconds: 40
  buffer_size: 100
  channel_active: 2           # 1 ch1 || 2 ch1ch2 enable
  sampling_frequency: 10000.0 # 10e3 Hz
  offset_force: 0

# Paths
paths:
  output_directory: "./aisa_platform_testing/file/csv_saved"
  csv_directory: "./aisa_platform_testing/file/csv_saved"
```

### Robot Settings

The `settings/robot_settings.yaml` file configures robot connection and behavior parameters:

- Robot IP address and port configurations
- Authentication credentials
- Connection timeout and retry settings
- Sampling configuration for data collection
- Data output paths

Actual configuration:

```yaml
# Robot Configuration
robot:
  ip_address: "192.168.50.101"
  auth_port: 5001
  tcp_port: 38152
  ssl_cert: "./aisa_platform_testing/file/robot_file/lio-p-rob-com.pem"

# Authentication credentials
auth:
  username: "fabio"
  password: "Covid192020!fp"

# Connection settings
connection:
  timeout: 5.0
  retries: 3

# Sampling configuration
sampling:
  collection_duration: 40  # Duration in seconds to collect data
  fixed_delay: 0.001       # Fixed delay between requests in seconds

# Data output configuration
data:
  output_directory: "./aisa_platform_testing/file/csv_saved/"  # Directory to save collected data
```

## Running the Applications

### Digilent Application

The Digilent application interfaces with Digilent measurement hardware to acquire data.

```bash
python3 app/app_digilent.py path_to_digilent_settings.yaml
```

Example:
```bash
python3 app/app_digilent.py settings/digilent_settings.yaml
```

Key features:
- Configures and connects to Digilent hardware based on settings
- Sets up waveform generator (frequency: 1000Hz, amplitude: 3V)
- Acquires data from specified channels at 10kHz sampling frequency
- Processes and saves measurement data to the configured output directory
- Supports real-time monitoring of measurements

### Robot Application

The Robot application handles robot control and communication.

```bash
python3 app/app_robot.py path_to_robot_settings.yaml
```

Example:
```bash
python3 app/app_robot.py settings/robot_settings.yaml
```

Key features:
- Establishes secure connection to the robot using SSL certificate
- Authenticates using provided credentials
- Records robot pose data for the configured collection duration (40 seconds)
- Saves collected data to the specified output directory
- Implements timeout handling and connection retries (up to 3 attempts)

### Synchronization Application

The Synchronization application coordinates data acquisition between Digilent devices and robot systems.

```bash
python3 app/app_sincronization.py path_to_robot_settings.yaml path_to_digilent_settings.yaml
```

Example:
```bash
python3 app/app_sincronization.py settings/robot_settings.yaml settings/digilent_settings.yaml
```

Key features:
- Synchronizes timing between Digilent measurements and robot movements
- Collects synchronized data over the configured collection period (40 seconds)
- Uses precise timing with minimal delay between samples (0.001 seconds)
- Creates coherent datasets with aligned timestamps
- Saves synchronized measurements to the configured output directory

## Installation

### Installing WaveForms SDK

The WaveForms SDK is required to interface with Digilent hardware. The SDK is included when you install the WaveForms application.

1. Download the required Debian packages:
   - ADEPT RUNTIME: `digilent.adept.runtime_2.27.9-amd64.deb`
   - WAVEFORMS: `digilent.waveforms_3.23.3_amd64.deb`

2. Install dependencies:
   ```bash
   sudo apt update
   sudo apt install build-essential cmake libusb-1.0-0-dev
   ```

3. Install the downloaded packages:
   ```bash
   sudo dpkg -i digilent.waveforms_3.23.3_amd64.deb
   sudo dpkg -i digilent.adept.runtime_2.27.9-amd64.deb
   ```

4. If there are dependency errors, run:
   ```bash
   sudo apt-get install -f
   ```

5. Verify installation by checking for required libraries:
   ```bash
   ls /usr/lib/libdwf.so
   ls /usr/include/digilent/waveforms*  # Should find the dwf.h header file
   ```

### Signal Configuration

The project is configured to generate and measure the following signals:

**Waveform Signal Generation:**
- Signal Type: Sine Wave
- Amplitude: 3V
- Period: 1ms
- Frequency: 1KHz

**Channel Output Data:**
- Load Cell (Voltage): Sampled at 10KHz
- Pad Potential Difference (Voltage): Sampled at 10KHz

## Data Output

Measurement data is saved in the configured output directory (`aisa_platform_testing/file/csv_saved/`):

- `channel1.csv`: Raw measurement data from Digilent channel 1
- `pose_data.csv`: Robot position and orientation data collected during the sampling period

The system is configured to collect data for 40 seconds at specified sampling rates:
- Digilent data is sampled at 10kHz
- Robot pose data is collected with a fixed delay of 0.001 seconds between requests


## Contact

[antoniocamposeo99@gmail.com]