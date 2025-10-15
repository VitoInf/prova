#!/usr/bin/env python3
import sys
import math
import yaml
from src.DigilentData import DigiletData
from library.plotting import CSVPlotter
import numpy as np 
def load_settings(settings_file):
    """
    Load settings from YAML file
    
    Parameters:
    - settings_file: path to the YAML configuration file
    
    Returns:
    - Dictionary containing all loaded settings
    """
    try:
        with open(settings_file, 'r') as file:
            config = yaml.safe_load(file)
        
        settings = {
            # Acquisition parameters
            'campioni_s': config['acquisition']['samples_per_second'],
            'recording_time_s': config['acquisition']['recording_time_seconds'],
            'buffer_size': config['acquisition']['buffer_size'],
            'channel_active': config['acquisition']['channel_active'],
            'sampling_frequency': config['acquisition']['sampling_frequency'],
            'offset_force': config['acquisition']['offset_force'],
            
            # Hardware parameters
            'R_shunt': config['hardware']['shunt_resistance'],
            'rms_input': config['hardware']['rms_input'],
            
            # Output directory
            'output_directory': config['paths']['output_directory'],
            'csv_directory': config['paths']['csv_directory'],
            # Input waveform parameters
            'input_wave_active': config['input_wavegen']['active'],
            'channel_input_waveform': config['input_wavegen']['channel'],
            'frequency_input_waveform': config['input_wavegen']['frequency'],
            'amplitude_input_waveform': config['input_wavegen']['amplitude'],
            'offset_input_waveform': config['input_wavegen']['offset']
        }
        
        # Disable waveform generator if not active
        if not settings['input_wave_active']:
            settings['channel_input_waveform'] = -1
        
        return settings, True
    
    except Exception as e:
        print(f"Error loading settings: {str(e)}")
        return {}, False

def main():
    try:
        # Default parameters
        settings = {
            'campioni_s': 100,                   # samples per second
            'recording_time_s': 20,              # recording time in seconds
            'R_shunt': 1e6/2,                    # shunt resistance in ohms
            'rms_input': 3 / math.sqrt(2),       # RMS input value
            'buffer_size': 100,                  # buffer size
            'channel_active': 1,            # active channels (binary)
            'sampling_frequency': 10e3,          # sampling frequency in Hz
            'offset_force': 0,                   # force offset
            'output_directory': "./data",        # default output directory
            'csv_directory': "./data",            # csv path
            'channel_input_waveform': 1,         # waveform generator channel
            'frequency_input_waveform': 1e3,     # frequency in Hz
            'amplitude_input_waveform': 3,       # amplitude in V
            'offset_input_waveform': 0           # offset in V

        }
        
        # Path to settings file
        settings_file = "./settings/digilent_settings.yaml"
        
        # If command line argument is provided, use it as settings file path
        if len(sys.argv) > 1:
            settings_file = sys.argv[1]
        
        # Load settings from YAML file
        loaded_settings, success = load_settings(settings_file)
        
        if success:
            print(f"Settings loaded from: {settings_file}")
            # Update default settings with loaded settings
            settings.update(loaded_settings)
        else:
            print("Using default parameters...")
        
        # Create DigiletData object
        print(type(settings['sampling_frequency']))
        digilet = DigiletData(
            settings['campioni_s'],
            settings['recording_time_s'],
            settings['R_shunt'],
            settings['rms_input'],
            settings['buffer_size'],
            settings['channel_active'],
            settings['sampling_frequency'],
            settings['offset_force']
        )
        
        # Configure waveform generator if needed
        if settings['channel_input_waveform'] != -1:
            digilet.configure_waveform_generator(
                settings['channel_input_waveform'],
                settings['frequency_input_waveform'],
                settings['amplitude_input_waveform'],
                settings['offset_input_waveform']
            )
        
        # Initialize scope
        print("Initializing scope...")
        digilet.init_scope()
        
        # Acquire datacassd\\
        print("Starting data acquisition...")
        digilet.acquire_data()
        
        # Save data to files
        print(f"Saving data to: {settings['output_directory']}")
        digilet.save_data_to_file(settings['output_directory'])
        
        print("Process completed successfully!")

        print("Plotting ... ")
        # Initialize plotter with the path
        print(f"Plotting data from: {settings['csv_directory']}")

        plotter = CSVPlotter(settings['csv_directory'])
        
        # Load CSV files
        plotter.load_csv('channel1.csv', header=None, transpose=True, data_id='ch1')
       
        # Create figure with 3 subplots
        plotter.create_figure(n_subplots=1, figsize=(12, 12), sharex=True)
        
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


        
    except Exception as e:
        print(f"Error in main: {str(e)}")
        return 1
    
    return 0

if __name__ == "__main__":
    sys.exit(main())