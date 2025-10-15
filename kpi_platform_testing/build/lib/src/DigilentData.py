import numpy as np
import os
import time
import math
import csv
import subprocess
from library.WF_SDK import device, scope, wavegen

class DigiletData:
    """
    Python implementation of DigiletData for data acquisition and capacitance measurement
    """
    
    def __init__(self, campioni_s:int, recording_time_s:int, R_shunt:float, rms_input:float,
                 buffer_size:int, channel:int, sampling_frequency:float, offset_force:float):
        """
        Constructor initializing all parameters and matrices
        """
        self._campioni_s = campioni_s
        self._recording_time_s = recording_time_s
        self._N = recording_time_s * campioni_s
        self._R_shunt = R_shunt
        self._rms_input = rms_input
        self._buffer_size = buffer_size
        self._channel = channel
        self._sampling_frequency = sampling_frequency
        self._offset_force = offset_force
        
        # Initialize waveform generator parameters
        self._channel_input_waveform = -1
        self._frequency_input_waveform = 0
        self._amplitude_input_waveform = 0
        self._offset_input_waveform = 0
        
        # Initialize matrices with appropriate sizes
        # self._capacitance_matrix = np.zeros((1, self._N))
        self._data_channel_matrix = [
            np.zeros((self._buffer_size, self._N)),  # Channel 0
            np.zeros((self._buffer_size, self._N))   # Channel 1
        ]
        self.data_ensamble = []
        # Device handle
        self._device_data = None
    
    def __del__(self):
        """
        Destructor to ensure device is closed
        """
        if self._device_data is not None:
            device.close(self._device_data)
            self._device_data = None
    
    def init_scope(self):
        """
        Initialize the scope with the specified parameters
        """
        
        # Open device
        self._device_data = device.open()
        # Check if device is Digital Discovery
        #if self._device_data.name != "Digital Discovery":
        #    print("Warning: Device is not Digital Discovery. Continuing anyway...")
        print(type(self._device_data))        # Initialize the scope with settings
        print(type(self._sampling_frequency))
        print(type(self._buffer_size))


        scope.open(self._device_data, self._sampling_frequency, self._buffer_size, self._channel,amplitude_range=100)

        # Set up triggering on scope channel 1
        #scope.trigger(self._device_data, True, scope.trigger_source.analog, 2, 0)

        if self._channel_input_waveform != -1:
            # Generate a signal with specified parameters
            print(type(self._device_data))        # Initialize the scope with settings
            print(type(self._channel_input_waveform))
            print(type(self._offset_input_waveform))
            print(type(self._frequency_input_waveform))
            print(type(self._amplitude_input_waveform))
            

            wavegen.generate(
                self._device_data, 
                self._channel_input_waveform, 
                wavegen.function.sine, 
                self._offset_input_waveform, 
                float(self._frequency_input_waveform), 
                self._amplitude_input_waveform
            )

        
        time.sleep(0.1)  # Wait 100ms for signal to stabilize
        
        print("Scope initialization complete")
    
    
    
    def acquire_data(self):
        """
        Acquire data from the device
        """
        try:
            for i in range(self._N):
                print(f"Recording {i+1} of {self._N}")
                
                # Record data from the scope
                t1 = time.time()
                data_ch = []
                data_ch = scope.record(self._device_data,self._channel)
                self.data_ensamble.append(data_ch)
                # Process data
                print(f"Size of data: {len(data_ch)}")
                
                t2 = time.time()
                time_used = t2 - t1
                # print(f"Time used: {time_used} seconds")
            
            self.processing_data()
            
            # Close instruments after acquisition
            scope.close(self._device_data)
            wavegen.close(self._device_data)
        
        except Exception as error:
            self.handle_error(error)


    def acquire_single_burst(self):
        """
        Acquisisce un singolo burst di dati invece dell'intera sequenza.
        Da aggiungere alla classe DigiletData.
        """
        try:
            # Record data from the scope
            t1 = time.time()
            # Record data from the scope (singolo burst)
            data_ch = scope.record(self._device_data, self._channel)
            self.data_ensamble.append(data_ch)

            t2 = time.time()
            time_used = t2 - t1
            # print(f"Time used: {time_used} seconds")
            return True
        except Exception as error:
            self.handle_error(error)
            return None
                    
        

    def processing_data(self):
        for i, (ch0,ch1) in enumerate(self.data_ensamble):
            self._data_channel_matrix[0][:, i] = np.array(ch0) * 500  # Channel 0 con scaling
            self._data_channel_matrix[1][:, i] = np.array(ch1) / 0.0005  # Channel 1 con scaling
            

    def get_latest_force_voltage(self):
        """
        Ottiene l'ultimo valore di forza in Volt dal canale 1
        """
        try:
            if self.data_ensamble and len(self.data_ensamble) > 0:
                latest_burst = self.data_ensamble[-1]
                if len(latest_burst) >= 2:
                    ch1_data = np.array(latest_burst[1])
                    if len(ch1_data) > 0:
                        # Restituisce la media del burst in Volt
                        return np.mean(ch1_data)
            return None
        except Exception as e:
            return None
        

    
    def save_data_to_file(self, directory):
        """
        Save data to CSV files
        """
        try:
            # Create directory if it doesn't exist
            os.makedirs(directory, exist_ok=True)
            
            # Save channel data
            self.save_matrix_to_csv(self._data_channel_matrix[0], f"{directory}/channel1.csv")
            self.save_matrix_to_csv(self._data_channel_matrix[1], f"{directory}/channel2.csv")
           
            
            print(f"Data saved successfully to {directory}")
        
        except Exception as e:
            print(f"Error saving data: {str(e)}")
    
    def save_matrix_to_csv(self, matrix, filename):
        """
        Helper function to save matrix to CSV
        """
        with open(filename, 'w', newline='') as file:
            writer = csv.writer(file)
            for i in range(matrix.shape[0]):
                row = [matrix[i, j] for j in range(matrix.shape[1])]
                writer.writerow(row)
    
    def configure_waveform_generator(self, channel_input_waveform, frequency_input_waveform, 
                                    amplitude_input_waveform, offset_input_waveform):
        """
        Configure the waveform generator
        """
        self._channel_input_waveform = channel_input_waveform
        self._frequency_input_waveform = frequency_input_waveform
        self._amplitude_input_waveform = amplitude_input_waveform
        self._offset_input_waveform = offset_input_waveform
    
    def handle_error(self, error):
        """
        Error handling
        """
        if hasattr(error, 'instrument') and hasattr(error, 'function') and hasattr(error, 'message'):
            print(f"Error: {error.instrument} -> {error.function} -> {error.message}")
        else:
            print(f"Error: {str(error)}")
        
        # Close the connection if device is open
        if self._device_data is not None:
            device.close(self._device_data)
            self._device_data = None
    
    # Setters
    def set_sampling_frequency(self, frequency):
        self._sampling_frequency = frequency
    
    def set_buffer_size(self, size):
        self._buffer_size = size
    
    def set_channel(self, channel):
        self._channel = channel
    
 
    def get_data_channel_matrix(self):
        return self._data_channel_matrix
    
    