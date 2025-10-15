import yaml
import os
import sys
import time
import threading
import numpy as np
import pandas as pd
from datetime import datetime
from pathlib import Path
from queue import Queue
import shutil
import signal
import atexit
 
# Import robot modules
from src.RobotConnection import RobotConnection
 
# Import Digilent modules
from src.DigilentData import DigiletData

class RealTimeMonitor:
    """Classe per il monitoraggio in tempo reale dei dati"""
    def __init__(self):
        self.current_z = None
        self.current_aio_01 = None
        self.current_force = 0.0
        self.pick_counter = 0
        self.pick_fail_counter = 0  # Counter per i pick falliti
        self.last_pick_counter_saved = 0  # Per tracciare quando salvare

        # Stato per il rilevamento dei pick con tre condizioni
        self.pick_state = "waiting"
        self.reference_force = None
        self.z_position_detected = False
        
        # MODIFICHE: Variabili per tracciare primo e ultimo dato di forza
        self.first_force_at_low_z = None   # Primo dato di forza a z_low
        self.last_force_at_high_z = None   # Ultimo dato di forza a z_high
        self.is_at_low_z = False           # Flag per sapere se siamo a z_low
        self.is_at_high_z = False          # Flag per sapere se siamo a z_high
        self.was_at_low_z = False          # Flag per sapere se siamo stati a z_low

        # SOGLIE PARAMETRIZZABILI
        self.z_thresholds = {
            "low": 425,    # mm - soglia bassa
            "high": 430    # mm - soglia alta
        }
        self.z_tolerance = 0.2          # mm - tolleranza per z
        
        # Soglie parametrizzabili per aio_01
        self.aio_01_target = 2.0        # Valore target per aio_01 durante il pick
        self.aio_01_tolerance = 0.2     # Tolleranza per aio_01
        
        # Soglia parametrizzabile per la forza
        self.force_threshold = 4.0      # Newton - differenza minima per rilevare pick
        
        # Parametri per il salvataggio incrementale
        self.auto_save_interval = 50   # Salva ogni N pick (parametrizzabile)
        
        # Lock per thread safety
        self.lock = threading.Lock()
        
        # Buffer per dati real-time
        self.latest_combined_data = None
        
        # Timestamp per tracciare i counter nel tempo
        self.counter_history = []

    def update_from_combined_data(self, combined_data):
        """Aggiorna direttamente dai combined_data del robot"""
        with self.lock:
            self.latest_combined_data = combined_data
            
            # Estrai z e aio_01 direttamente
            if 'state_group_data' in combined_data and 'aio_01' in combined_data:
                pose_data = combined_data['state_group_data']['data']
                self.current_z = float(pose_data['z']['value'])
                self.current_aio_01 = float(combined_data['aio_01'])

    def update_force_data(self, force_newtons):
        """Aggiorna i dati della forza"""
        with self.lock:
            self.current_force = force_newtons

    def check_pick_conditions(self):
        """Controlla le condizioni per il rilevamento di un pick con tre parametri"""
        if self.current_z is None or self.current_aio_01 is None:
            return False

        pick_detected = False
        
        # Controlla il pick completo (z + aio + forza)
        if self._check_complete_pick():
            pick_detected = True
        
        return pick_detected

    def _check_complete_pick(self):
        """
        Controlla pick completo: z_low→z_high + aio_01=target + differenza_forza≥threshold
        MODIFICA: Prende il PRIMO dato di forza a z_low e l'ULTIMO dato di forza a z_high
        """
        pick_detected = False
        
        # Verifica che aio_01 sia uguale al valore target (con tolleranza)
        if self.current_aio_01 is not None and abs(self.current_aio_01 - self.aio_01_target) < self.aio_01_tolerance:
            
            # Determina la posizione Z attuale
            currently_at_low_z = abs(self.current_z - self.z_thresholds["low"]) < self.z_tolerance
            currently_at_high_z = abs(self.current_z - self.z_thresholds["high"]) < self.z_tolerance
            
            # GESTIONE POSIZIONE Z_LOW
            if currently_at_low_z:
                if not self.is_at_low_z:
                    # PRIMO ingresso in z_low: salva il PRIMO dato di forza
                    self.first_force_at_low_z = self.current_force
                    self.is_at_low_z = True
                    self.was_at_low_z = True
                    self.is_at_high_z = False  # Reset flag z_high
                    #print(f"[PICK-MONITOR] Primo ingresso a z_low: z={self.current_z:.1f}mm, prima_forza={self.first_force_at_low_z:.2f}N")
                # Se siamo già a z_low, non facciamo nulla (manteniamo il primo valore)
                
            elif self.is_at_low_z:
                # Uscita da z_low
                self.is_at_low_z = False
                #print(f"[PICK-MONITOR] Uscita da z_low: z={self.current_z:.1f}mm")
            
            # GESTIONE POSIZIONE Z_HIGH
            if currently_at_high_z and self.was_at_low_z:
                if not self.is_at_high_z:
                    # PRIMO ingresso in z_high dopo essere stati a z_low
                    self.is_at_high_z = True
                    #print(f"[PICK-MONITOR] Primo ingresso a z_high: z={self.current_z:.1f}mm")
                
                # AGGIORNA SEMPRE l'ultimo dato di forza finché siamo a z_high
                self.last_force_at_high_z = self.current_force
                
            elif self.is_at_high_z and not currently_at_high_z:
                # Uscita da z_high: ora possiamo valutare il pick
                self.is_at_high_z = False
                
                if self.first_force_at_low_z is not None and self.last_force_at_high_z is not None:
                    force_difference = abs(self.last_force_at_high_z - self.first_force_at_low_z)
                    
                    #print(f"[PICK-MONITOR] Uscita da z_high: z={self.current_z:.1f}mm, ultima_forza={self.last_force_at_high_z:.2f}N")
                    #print(f"[PICK-MONITOR] Differenza forza: {force_difference:.2f}N (soglia: {self.force_threshold}N)")
                    #print(f"[PICK-MONITOR] Prima forza (z_low): {self.first_force_at_low_z:.2f}N")
                    #print(f"[PICK-MONITOR] Ultima forza (z_high): {self.last_force_at_high_z:.2f}N")
                    
                    if force_difference >= self.force_threshold:
                        # PICK RIUSCITO
                        self.pick_counter += 1
                        #print(f"\n[PICK SUCCESS] ✓ Pick rilevato! Counter: {self.pick_counter}")
                        #print(f"  - Movimento: {self.z_thresholds['low']}→{self.z_thresholds['high']}mm")
                        #print(f"  - AIO_01: {self.current_aio_01:.1f} (target: {self.aio_01_target})")
                        #print(f"  - Differenza forza: {force_difference:.2f}N (soglia: {self.force_threshold}N)")
                        #print(f"  - Prima forza (z_low): {self.first_force_at_low_z:.2f}N")
                        #print(f"  - Ultima forza (z_high): {self.last_force_at_high_z:.2f}N")
                        pick_detected = True
                    else:
                        # PICK FALLITO (movimento corretto ma forza insufficiente)
                        self.pick_fail_counter += 1
                        #print(f"\n[PICK FAILED] ✗ Pick fallito! Fail Counter: {self.pick_fail_counter}")
                        #print(f"  - Movimento: {self.z_thresholds['low']}→{self.z_thresholds['high']}mm")
                        #print(f"  - AIO_01: {self.current_aio_01:.1f} (target: {self.aio_01_target})")
                        #print(f"  - Differenza forza: {force_difference:.2f}N < {self.force_threshold}N")
                        #print(f"  - Prima forza (z_low): {self.first_force_at_low_z:.2f}N")
                        #print(f"  - Ultima forza (z_high): {self.last_force_at_high_z:.2f}N")
                
                # Reset per il prossimo ciclo
                self._reset_pick_cycle()
                
        else:
            # Se aio_01 non è target, reset completo
            if self.was_at_low_z or self.is_at_low_z or self.is_at_high_z:
                #print(f"[PICK-MONITOR] Reset: AIO_01={self.current_aio_01:.1f} != target {self.aio_01_target}")
                self._reset_pick_cycle()
                
        return pick_detected

    def _reset_pick_cycle(self):
        """Reset di tutte le variabili per il prossimo ciclo di pick"""
        self.first_force_at_low_z = None
        self.last_force_at_high_z = None
        self.is_at_low_z = False
        self.is_at_high_z = False
        self.was_at_low_z = False
        self.z_position_detected = False  # Compatibilità con il codice esistente

    def should_save(self):
        """Controlla se è necessario salvare (ogni auto_save_interval pick)"""
        total_operations = self.pick_counter + self.pick_fail_counter
        last_total_saved = self.last_pick_counter_saved
        return (total_operations - last_total_saved) >= self.auto_save_interval

    def update_counter_history(self, timestamp):
        """Aggiorna la storia dei counter con timestamp"""
        self.counter_history.append({
            'timestamp': timestamp,
            'pick_counter': self.pick_counter,
            'pick_fail_counter': self.pick_fail_counter,
            'total_attempts': self.pick_counter + self.pick_fail_counter,
            'current_z': self.current_z,
            'current_aio_01': self.current_aio_01,
            'current_force': self.current_force,
            'first_force_at_low_z': self.first_force_at_low_z,
            'last_force_at_high_z': self.last_force_at_high_z
        })

    def mark_saved(self):
        """Marca l'ultimo salvataggio"""
        self.last_pick_counter_saved = self.pick_counter + self.pick_fail_counter
        
    def get_counter_data(self):
        """Restituisce i dati dei counter per il salvataggio"""
        return self.counter_history.copy()

    def print_real_time_data(self):
        """Stampa i dati in tempo reale"""
        if self.current_z is not None and self.current_aio_01 is not None:
            total_attempts = self.pick_counter + self.pick_fail_counter
            success_rate = (self.pick_counter / total_attempts * 100) if total_attempts > 0 else 0
            
            # Aggiungi informazioni sullo stato del pick
            status_info = ""
            if self.is_at_low_z:
                status_info = f", @LOW_Z(prima_forza:{self.first_force_at_low_z:.2f}N)"
            elif self.is_at_high_z:
                status_info = f", @HIGH_Z(ultima_forza:{self.last_force_at_high_z:.2f}N)"
            elif self.was_at_low_z:
                status_info = f", POST_LOW_Z"
                
            print(f"\r[REAL-TIME] z={self.current_z:.1f}mm, aio_01={self.current_aio_01:.1f}, "
                  f"forza={self.current_force:.2f}N, picks={self.pick_counter}, "
                  f"fails={self.pick_fail_counter}, success={success_rate:.1f}%{status_info}", 
                  end="", flush=True)
        else:
            print(f"\r[REAL-TIME] Waiting for data... picks={self.pick_counter}, "
                  f"fails={self.pick_fail_counter}", 
                  end="", flush=True)

class SynchronizedAcquisition:
    """
    Classe che gestisce l'acquisizione sincronizzata dei dati dal robot e dal dispositivo Digilent.
    """
    
    def __init__(self, robot_config_path, digilent_config_path):
        """
        Inizializza l'acquisizione sincronizzata.
        
        Parameters:
        - robot_config_path: percorso del file di configurazione del robot
        - digilent_config_path: percorso del file di configurazione del dispositivo Digilent
        """
        self.timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.robot_config = self.load_config(robot_config_path)
        self.digilent_config = self.load_digilent_settings(digilent_config_path)
        print(self.digilent_config)
         
        # Inizializza il monitor real-time
        self.real_time_monitor = RealTimeMonitor()
        
        # Crea una directory comune per i dati sincronizzati
        self.sync_data_dir = f"./data/synchronized_{self.timestamp}"
        self.robot_data_file = None
        self.digilent_data_file = None  # Aggiungi file specifico per Digilent
        self.digilent_complete = threading.Event()
        self.robot_complete = threading.Event()

        self.sync_barrier = threading.Barrier(1)
        self.acquisition_start_time = None
        self.time_reference = None  # Tempo di riferimento comune
        
        # Parametri temporali specifici
        self.robot_target_hz = 19.5
        self.digilent_burst_hz = 20  # 10 campioni al secondo
        self.digilent_samples_per_burst = 1
        self.digilent_sampling_rate = 20  # Hz

        # Configurazione dell'acquisizione sincronizzata
        robot_duration = self.robot_config['sampling']['collection_duration']
        digilent_duration = self.digilent_config['acquisition']['recording_time_seconds']
        
        self.sync_config = {
            'duration': min(robot_duration, digilent_duration),
            'output_directory': self.sync_data_dir
        }
        
        # Buffer per salvataggio incrementale
        self.collected_robot_data = []
        self.collected_digilent_data = []  # Aggiungi buffer per Digilent
        self.counter_data_file = None  # File per i dati dei counter
        
        # Parametri per il salvataggio incrementale (presi dal monitor)
        self.auto_save_interval = self.real_time_monitor.auto_save_interval
        
        # Flag per tracciare se è in corso un salvataggio di emergenza
        self.emergency_save_in_progress = False
        
        # Assicurati che la directory esista
        os.makedirs(self.sync_data_dir, exist_ok=True)
        
        # Inizializza le connessioni
        self.init_robot_connection()
        self.init_digilent_connection()
        
        # Registra i gestori per il salvataggio di emergenza
        self.setup_emergency_handlers()

    def setup_emergency_handlers(self):
        """Configura i gestori per il salvataggio di emergenza in caso di interruzione"""
        # Gestore per SIGINT (Ctrl+C) e SIGTERM
        signal.signal(signal.SIGINT, self.emergency_save_handler)
        signal.signal(signal.SIGTERM, self.emergency_save_handler)
        
        # Registra anche una funzione da eseguire all'uscita
        atexit.register(self.perform_emergency_save)
        
        print("[INFO] Gestori di emergenza configurati (Ctrl+C per salvare e uscire)")

    def emergency_save_handler(self, signum, frame):
        """Gestore per i segnali di interruzione"""
        print(f"\n\n[EMERGENCY] Segnale di interruzione ricevuto (signal {signum})")
        self.perform_emergency_save()
        sys.exit(0)

    def save_digilent_data_manual(self, output_file=None):
        """Salva manualmente i dati Digilent in formato CSV"""
        try:
            if not hasattr(self.digilent, 'data_ensamble') or not self.digilent.data_ensamble:
                print("[WARNING] Nessun dato Digilent da salvare")
                return False
            
            if output_file is None:
                output_file = self.digilent_data_file or os.path.join(self.sync_data_dir, f"digilent_data_{self.timestamp}.csv")
            
            # Crea la directory se non esiste
            os.makedirs(os.path.dirname(output_file), exist_ok=True)
            
            # Prepara i dati per il salvataggio
            all_data = []
            
            for burst_idx, burst_data in enumerate(self.digilent.data_ensamble):
                if isinstance(burst_data, (list, tuple)) and len(burst_data) >= 2:
                    ch0_data = burst_data[0]  # Canale 0 (forza)
                    ch1_data = burst_data[1]  # Canale 1 (se presente)
                    
                    # Aggiungi ogni campione con il suo indice
                    for sample_idx, (ch0_val, ch1_val) in enumerate(zip(ch0_data, ch1_data)):
                        # Calcola la forza in Newton
                        force_volts = ch0_val
                        force_grams = force_volts * 500.0  # Sensibilità cella
                        force_newtons = force_grams * 0.00981
                        
                        # Applica offset se configurato
                        if hasattr(self.digilent, '_offset_force'):
                            force_newtons -= self.digilent._offset_force
                        
                        all_data.append({
                            'burst_index': burst_idx,
                            'sample_index': sample_idx,
                            'ch0_volts': ch0_val,
                            'ch1_volts': ch1_val,
                            'force_newtons': force_newtons,
                            'timestamp': burst_idx / self.digilent_burst_hz + sample_idx / self.digilent_sampling_rate
                        })
            
            # Salva in CSV
            if all_data:
                df = pd.DataFrame(all_data)
                df.to_csv(output_file, index=False)
                print(f"[DIGILENT-SAVE] Salvati {len(all_data)} campioni in {output_file}")
                return True
            else:
                print("[WARNING] Nessun dato valido da salvare per Digilent")
                return False
                
        except Exception as e:
            print(f"[ERROR] Errore nel salvataggio manuale Digilent: {e}")
            import traceback
            traceback.print_exc()
            return False

    def perform_emergency_save(self):
        """Esegue il salvataggio di emergenza di tutti i dati"""
        if self.emergency_save_in_progress:
            return  # Evita salvataggi multipli
            
        self.emergency_save_in_progress = True
        
        try:
            print("\n[EMERGENCY] Inizio salvataggio di emergenza...")
            
            # Ferma i thread di acquisizione
            self.robot_complete.set()
            self.digilent_complete.set()
            
            # 1. Salva i dati del robot
            if self.robot_data_file and self.collected_robot_data:
                try:
                    print(f"[EMERGENCY] Salvataggio {len(self.collected_robot_data)} record robot...")
                    self.robot.save_pose_data(self.collected_robot_data, self.robot_data_file)
                    print(f"[EMERGENCY] ✓ Dati robot salvati in {self.robot_data_file}")
                except Exception as e:
                    print(f"[EMERGENCY] ✗ Errore salvataggio robot: {e}")
            
            # 2. Salva i dati dei counter
            if self.counter_data_file:
                try:
                    print(f"[EMERGENCY] Salvataggio dati counter...")
                    self.save_counter_data()
                    print(f"[EMERGENCY] ✓ Dati counter salvati in {self.counter_data_file}")
                except Exception as e:
                    print(f"[EMERGENCY] ✗ Errore salvataggio counter: {e}")
            
            # 3. Salva i dati Digilent con metodo di backup
            try:
                print(f"[EMERGENCY] Salvataggio dati Digilent...")
                
                # Prova prima il metodo originale
                success = False
                if hasattr(self.digilent, 'save_data_to_file'):
                    try:
                        output_dir = self.digilent_config['paths']['output_directory']
                        self.digilent.save_data_to_file(output_dir)
                        print(f"[EMERGENCY] ✓ Dati Digilent salvati con metodo originale in {output_dir}")
                        success = True
                    except Exception as e:
                        print(f"[EMERGENCY] Metodo originale Digilent fallito: {e}")
                
                # Se il metodo originale fallisce, usa il metodo manuale
                if not success:
                    emergency_digilent_file = os.path.join(self.sync_data_dir, f"emergency_digilent_data_{self.timestamp}.csv")
                    if self.save_digilent_data_manual(emergency_digilent_file):
                        print(f"[EMERGENCY] ✓ Dati Digilent salvati con metodo di backup in {emergency_digilent_file}")
                    else:
                        print(f"[EMERGENCY] ✗ Fallimento anche del metodo di backup Digilent")
                        
            except Exception as e:
                print(f"[EMERGENCY] ✗ Errore salvataggio Digilent: {e}")
            
            # 4. Crea metadati di emergenza
            self.create_emergency_metadata()
            
            print("[EMERGENCY] ✓ Salvataggio di emergenza completato!")
            print(f"[EMERGENCY] Statistiche finali:")
            print(f"  - Pick riusciti: {self.real_time_monitor.pick_counter}")
            print(f"  - Pick falliti: {self.real_time_monitor.pick_fail_counter}")
            print(f"  - Tentativi totali: {self.real_time_monitor.pick_counter + self.real_time_monitor.pick_fail_counter}")
            
        except Exception as e:
            print(f"[EMERGENCY] Errore durante il salvataggio di emergenza: {e}")
            import traceback
            traceback.print_exc()

    def create_emergency_metadata(self):
        """Crea metadati specifici per il salvataggio di emergenza"""
        try:
            total_attempts = self.real_time_monitor.pick_counter + self.real_time_monitor.pick_fail_counter
            success_rate = (self.real_time_monitor.pick_counter / total_attempts * 100) if total_attempts > 0 else 0
            
            metadata = {
                'emergency_save': True,
                'timestamp': datetime.now().strftime("%Y%m%d_%H%M%S"),
                'reason': 'User interruption or program termination',
                'pick_counter': self.real_time_monitor.pick_counter,
                'pick_fail_counter': self.real_time_monitor.pick_fail_counter,
                'total_attempts': total_attempts,
                'success_rate_percent': round(success_rate, 2),
                'robot_records_saved': len(self.collected_robot_data),
                'counter_records_saved': len(self.real_time_monitor.counter_history),
                'digilent_bursts_saved': len(self.digilent.data_ensamble) if hasattr(self.digilent, 'data_ensamble') else 0,
                'files_created': {
                    'robot_data': os.path.basename(self.robot_data_file) if self.robot_data_file else 'not_created',
                    'counter_data': os.path.basename(self.counter_data_file) if self.counter_data_file else 'not_created',
                    'digilent_data': os.path.basename(self.digilent_data_file) if self.digilent_data_file else 'emergency_backup_used'
                },
                'pick_parameters': {
                    'z_low_threshold': self.real_time_monitor.z_thresholds["low"],
                    'z_high_threshold': self.real_time_monitor.z_thresholds["high"],
                    'z_tolerance': self.real_time_monitor.z_tolerance,
                    'aio_01_target': self.real_time_monitor.aio_01_target,
                    'aio_01_tolerance': self.real_time_monitor.aio_01_tolerance,
                    'force_threshold': self.real_time_monitor.force_threshold
                }
            }
            
            metadata_file = os.path.join(self.sync_data_dir, f"emergency_metadata_{self.timestamp}.yaml")
            with open(metadata_file, 'w') as file:
                yaml.dump(metadata, file, default_flow_style=False)
            
            print(f"[EMERGENCY] Metadati salvati in: {metadata_file}")
            
        except Exception as e:
            print(f"[EMERGENCY] Errore nella creazione dei metadati: {e}")

    def get_synchronized_timestamp(self):
        """Restituisce un timestamp sincronizzato basato sul tempo di riferimento comune."""
        if self.time_reference is None:
            self.time_reference = time.time()
        return time.time() - self.time_reference
    
    def load_config(self, config_file):
        """Carica la configurazione del robot dal file YAML."""
        try:
            with open(config_file, 'r') as file:
                config = yaml.safe_load(file)
                print(f"[INFO] Caricata configurazione del robot da {config_file}")
                
                # Verifica e imposta valori predefiniti se mancano chiavi necessarie
                if 'robot' not in config:
                    config['robot'] = {
                        'ip_address': '127.0.0.1',
                        'auth_port': 5000,
                        'tcp_port': 5001,
                        'ssl_cert': None
                    }
                    
                if 'auth' not in config:
                    config['auth'] = {
                        'username': 'user',
                        'password': 'password'
                    }
                    
                return config
        except Exception as e:
            print(f"[ERROR] Impossibile caricare la configurazione del robot: {e}")
            sys.exit(1)
    
    def load_digilent_settings(self, settings_file):
        """Carica le impostazioni del dispositivo Digilent dal file YAML."""
        try:
            print(settings_file)
            with open(settings_file, 'r') as file:
                config = yaml.safe_load(file)
            
            return config
        
        except Exception as e:
            print(f"Errore durante il caricamento delle impostazioni Digilent: {str(e)}")
            sys.exit(1)
    
    def init_robot_connection(self):
        """Inizializza la connessione al robot."""
        self.robot = RobotConnection(
            ip=self.robot_config['robot']['ip_address'],
            auth_port=self.robot_config['robot']['auth_port'],
            tcp_port=self.robot_config['robot']['tcp_port'],
            ssl_cert=self.robot_config['robot']['ssl_cert'],
            username=self.robot_config['auth']['username'],
            password=self.robot_config['auth']['password']
        )
    
    def init_digilent_connection(self):
        """Inizializza la connessione al dispositivo Digilent."""
        self.digilent = DigiletData(
            self.digilent_config['acquisition']['samples_per_second'],
            self.digilent_config['acquisition']['recording_time_seconds'],
            self.digilent_config['hardware']['shunt_resistance'],
            self.digilent_config['hardware']['rms_input'],
            self.digilent_config['acquisition']['buffer_size'],
            self.digilent_config['acquisition']['channel_active'],
            self.digilent_config['acquisition']['sampling_frequency'],
            self.digilent_config['acquisition']['offset_force']
        )
        
        # Configura il generatore di forme d'onda se necessario
        if self.digilent_config['input_wavegen']['channel'] != -1:
            self.digilent.configure_waveform_generator(
                self.digilent_config['input_wavegen']['channel'],
                self.digilent_config['input_wavegen']['frequency'],
                self.digilent_config['input_wavegen']['amplitude'],
                self.digilent_config['input_wavegen']['offset']
            )

    def start_real_time_monitoring(self):
        """Avvia il thread per il monitoraggio in tempo reale"""
        self.monitor_thread = threading.Thread(target=self.real_time_data_processor, daemon=True)
        self.monitor_thread.start()

    def real_time_data_processor(self):
        """Processore dei dati in tempo reale - CLONA DIRETTAMENTE combined_data"""
        print("\n[INFO] Avvio monitoraggio in tempo reale...")
        
        # Debug counters
        data_counter = 0
        
        while not (self.robot_complete.is_set() and self.digilent_complete.is_set()):
            try:
                # Il receiver thread del robot sta già popolando la coda
                # Dobbiamo solo processare i dati il più velocemente possibile
                
                # Flag per verificare se abbiamo processato dati
                data_processed = False
                
                # Processa TUTTI i dati disponibili nella coda
                while hasattr(self.robot, 'data_queue') and not self.robot.data_queue.empty():
                    try:
                        robot_data = self.robot.data_queue.get_nowait()
                        if robot_data and 'data' in robot_data:
                            combined_data = robot_data['data']
                            
                            # CLONA direttamente i combined_data nel monitor
                            self.real_time_monitor.update_from_combined_data(combined_data)
                            data_processed = True
                            data_counter += 1
                            
                            # Aggiungi ai dati raccolti per il salvataggio
                            self.collected_robot_data.append(robot_data)
                            
                            # Debug ogni 100 dati
                            # if data_counter % 100 == 0:
                                #print(f"\n[DEBUG] Dati processati: {data_counter}, z={self.real_time_monitor.current_z}, aio_01={self.real_time_monitor.current_aio_01}")
                            
                    except:
                        break

                # Processa i dati della forza SOLO se abbiamo processato dati robot
                if data_processed:
                    self.process_force_data_realtime()

                    # Controlla le condizioni per i pick SOLO dopo aver aggiornato tutti i dati
                    pick_detected = self.real_time_monitor.check_pick_conditions()
                    
                    # Aggiorna la storia dei counter con timestamp
                    if robot_data and 'timestamp' in robot_data:
                        self.real_time_monitor.update_counter_history(robot_data['timestamp'])
                    
                    # Se un pick è stato rilevato, controlla se salvare
                    if pick_detected and self.real_time_monitor.should_save():
                        self.perform_incremental_save()

                # Stampa i dati in tempo reale
                self.real_time_monitor.print_real_time_data()

                # Sleep minimo per non bloccare la CPU
                time.sleep(0.001)
                
            except Exception as e:
                print(f"\n[ERROR] Errore nel processore real-time: {e}")
                import traceback
                traceback.print_exc()
                time.sleep(0.1)

        print(f"\n[INFO] Monitoraggio real-time completato. Totale dati processati: {data_counter}")

    def process_force_data_realtime(self):
        """Processa i dati della forza in tempo reale"""
        try:
            # Controlla se esistono dati nella lista data_ensamble
            if hasattr(self.digilent, 'data_ensamble') and len(self.digilent.data_ensamble) > 0:
                # Prendi l'ultimo burst acquisito
                latest_burst = self.digilent.data_ensamble[-1]
                
                # Verifica che ci siano almeno 2 canali (ch0, ch1)
                if isinstance(latest_burst, (list, tuple)) and len(latest_burst) >= 2:
                    # Channel 0 per la forza (indice 0)
                    ch0_data = latest_burst[0]
                    if ch0_data and len(ch0_data) > 0:
                        # Converti in array numpy
                        force_array = np.array(ch0_data)
                        
                        # I dati sono già in Volt, quindi conversione diretta
                        force_volts = np.mean(force_array)
                        
                        # Converti in Newton usando la sensibilità della cella
                        # Sensibilità: 500g/V → force_grams = volts * 500
                        # Conversione g→N: force_newtons = grams * 0.00981
                        force_grams = force_volts * 500.0
                        force_newtons = force_grams * 0.00981

                        # Applica offset se configurato
                        if hasattr(self.digilent, '_offset_force'):
                            force_newtons -= self.digilent._offset_force

                        # Aggiorna il valore nel monitor
                        self.real_time_monitor.update_force_data(force_newtons)

        except Exception as e:
            if not hasattr(self, '_error_shown'):
                print(f"\n[ERROR] Errore lettura forza: {e}")
                import traceback
                traceback.print_exc()
                self._error_shown = True

    def perform_incremental_save(self):
        """Esegue il salvataggio incrementale dei dati"""
        try:
            total_attempts = self.real_time_monitor.pick_counter + self.real_time_monitor.pick_fail_counter
            print(f"\n[AUTO-SAVE] Salvataggio automatico dopo {total_attempts} tentativi di pick...")
            
            # 1. Salva i dati del robot
            if self.robot_data_file and self.collected_robot_data:
                try:
                    # Usa il metodo save_pose_data del robot per mantenere il formato corretto
                    self.robot.save_pose_data(self.collected_robot_data, self.robot_data_file)
                    print(f"[AUTO-SAVE] ✓ Salvati {len(self.collected_robot_data)} record robot in {self.robot_data_file}")
                except Exception as e:
                    print(f"[AUTO-SAVE] ✗ Errore salvataggio robot: {e}")
            
            # 2. Salva i dati dei counter
            if self.counter_data_file:
                try:
                    self.save_counter_data()
                    print(f"[AUTO-SAVE] ✓ Salvati dati counter in {self.counter_data_file}")
                except Exception as e:
                    print(f"[AUTO-SAVE] ✗ Errore salvataggio counter: {e}")
            
            # 3. Salva i dati Digilent con metodo migliorato
            try:
                # Prova prima il metodo originale
                success = False
                if hasattr(self.digilent, 'save_data_to_file'):
                    try:
                        output_dir = self.digilent_config['paths']['output_directory']
                        self.digilent.save_data_to_file(output_dir)
                        print(f"[AUTO-SAVE] ✓ Salvati dati Digilent con metodo originale in {output_dir}")
                        success = True
                    except Exception as e:
                        print(f"[AUTO-SAVE] Metodo originale Digilent fallito: {e}")
                
                # Se il metodo originale fallisce, usa il metodo manuale
                if not success:
                    if self.save_digilent_data_manual():
                        print(f"[AUTO-SAVE] ✓ Salvati dati Digilent con metodo di backup")
                    else:
                        print(f"[AUTO-SAVE] ✗ Fallimento anche del metodo di backup Digilent")
                        
            except Exception as e:
                print(f"[AUTO-SAVE] ✗ Errore salvataggio Digilent: {e}")
            
            # Marca come salvato
            self.real_time_monitor.mark_saved()
            print("[AUTO-SAVE] Completato!")
            
        except Exception as e:
            print(f"\n[ERROR] Errore durante il salvataggio incrementale: {e}")
            import traceback
            traceback.print_exc()
    
    def save_counter_data(self):
        """Salva i dati dei counter in un file CSV"""
        try:
            counter_data = self.real_time_monitor.get_counter_data()
            
            if not counter_data:
                return
            
            # Crea un DataFrame pandas per facilità
            df = pd.DataFrame(counter_data)
            
            # Salva in CSV (sovrascrive con tutti i dati accumulati)
            df.to_csv(self.counter_data_file, index=False)
            
            print(f"[COUNTER-SAVE] Salvati {len(counter_data)} record di counter")
            
        except Exception as e:
            print(f"\n[ERROR] Errore nel salvataggio dei dati counter: {e}")
    
    def acquire_digilent_data(self):
        """Acquisisce i dati dal dispositivo Digilent in un thread separato."""
        try:
            print("[INFO] Avvio acquisizione dati dal dispositivo Digilent...")
            
            # Inizializza lo scope
            print("Inizializzazione scope...")
            self.digilent.init_scope()
            
            # SINCRONIZZAZIONE: attendi Robot
            print(f"[INFO] Digilent pronto (burst: {self.digilent_burst_hz} Hz), attendo Robot...")
            self.sync_barrier.wait()
            
            # Usa il tempo di riferimento comune
            if self.time_reference is None:
                self.time_reference = time.time()
            print(f"[INFO] Inizio acquisizione Digilent - Burst ogni {1.0/self.digilent_burst_hz:.2f}s")
            
            # Acquisizione sincronizzata con burst
            self.acquire_digilent_with_timing()
            
            # Salva i dati finali con metodo migliorato
            try:
                if hasattr(self.digilent, 'save_data_to_file'):
                    self.digilent.save_data_to_file(self.digilent_config['paths']['output_directory'])
                    print("[INFO] Digilent completato con metodo originale.")
                else:
                    self.save_digilent_data_manual()
                    print("[INFO] Digilent completato con metodo di backup.")
            except Exception as e:
                print(f"[WARNING] Metodo originale Digilent fallito: {e}")
                self.save_digilent_data_manual()
                print("[INFO] Digilent completato con metodo di backup.")
            
        except Exception as e:
            print(f"[ERROR] Errore durante l'acquisizione dei dati Digilent: {e}")
        finally:
            # Segnala che l'acquisizione dei dati Digilent è completata
            self.digilent_complete.set()

    def acquire_digilent_with_timing(self):
        """Acquisisce dati Digilent con timing sincronizzato."""
        burst_interval = 1.0 / self.digilent_burst_hz  # 0.1 secondi tra burst
        total_bursts = int(self.sync_config['duration']) * self.digilent_burst_hz  
        
        print(f"[INFO] Digilent: {total_bursts} burst totali, intervallo {burst_interval:.3f}s")
        
        # Modifica i parametri del Digilent per un singolo burst
        original_N = self.digilent._N
        self.digilent._N = total_bursts * self.digilent_burst_hz  
        
        # Acquisizione temporizzata
        start_time = time.time()
        
        for burst_idx in range(total_bursts):
            
            # Timestamp sincronizzato per questo burst
            sync_timestamp = self.get_synchronized_timestamp()
            
            #print(f"[INFO] Burst {burst_idx+1}/{total_bursts} - Timestamp: {sync_timestamp:.3f}s")
            print(f"  Timestamp: {sync_timestamp:.3f}s")

            try:
                # Acquisisce un singolo burst
                self.digilent.acquire_single_burst()
                            
            except Exception as e:
                print(f"[ERROR] Errore nel burst {burst_idx+1}: {e}")
                continue
                
            if(self.robot_complete.is_set()):
                print(f"[INFO] : FINISH DIGILENT ")
                break
            
        self.digilent._data_channel_matrix =  [
            np.zeros((self.digilent._buffer_size, len(self.digilent.data_ensamble))),  # Channel 0
            np.zeros((self.digilent._buffer_size, len(self.digilent.data_ensamble)))   # Channel 1
        ]
        self.digilent.processing_data()
        print(f"[INFO] Completati {total_bursts} burst in {time.time() - start_time:.2f}s")

    def acquire_robot_data(self):
        """Acquisisce i dati dal robot in un thread separato"""
        try:
            print("[INFO] Avvio acquisizione dati dal robot...")
            
            # Ottieni i valori di configurazione
            robot_delay = self.robot_config.get('sampling', {}).get('fixed_delay', 0.001)
            
            # Connetti al robot
            self.robot.authenticate()
            self.robot.connect()
            self.robot.start_receiver()
            
            # PUNTO DI SINCRONIZZAZIONE
            print("[INFO] Robot pronto, attendo sincronizzazione con Digilent...")
            self.sync_barrier.wait()
            
            # Registra il tempo di inizio acquisizione
            if self.acquisition_start_time is None:
                self.acquisition_start_time = time.time()
            
            print("[INFO] Inizio acquisizione sincronizzata - Robot")
            
            # Costruisci il percorso del file
            output_dir = self.robot_config.get('paths', {}).get('output_directory', './file/csv_saved/')
            if not output_dir:
                output_dir = self.robot_config.get('data', {}).get('output_directory', './file/csv_saved/')
            
            # Assicurati che la directory esista
            os.makedirs(output_dir, exist_ok=True)
            
            # Nome del file di output SENZA timestamp (per sovrascrivere)
            self.robot_data_file = os.path.join(output_dir, 'pose_data.csv')
            self.counter_data_file = os.path.join(output_dir, 'counter_data.csv')
            self.digilent_data_file = os.path.join(output_dir, f'digilent_data_{self.timestamp}.csv')
            
            print(f"[INFO] Salvataggio dati robot in: {self.robot_data_file}")
            print(f"[INFO] Salvataggio dati counter in: {self.counter_data_file}")
            print(f"[INFO] Salvataggio dati Digilent in: {self.digilent_data_file}")
            
            # Loop di acquisizione
            start_time = time.time()
            duration = self.sync_config['duration']
            
            while time.time() - start_time < duration:
                # Invia richiesta dati
                self.robot.request_data()
                
                # Piccolo delay
                if robot_delay > 0:
                    time.sleep(robot_delay)
            
            print(f"[INFO] Raccolta dati robot completata.")
            
        except Exception as e:
            print(f"[ERROR] Errore durante l'acquisizione dei dati dal robot: {e}")
            import traceback
            traceback.print_exc()
        finally:
            # Salva i dati finali
            if self.collected_robot_data:
                try:
                    self.robot.save_pose_data(self.collected_robot_data, self.robot_data_file)
                    print(f"[INFO] ✓ Salvati {len(self.collected_robot_data)} record finali robot")
                except Exception as e:
                    print(f"[ERROR] ✗ Errore salvataggio finale robot: {e}")
            
            # Salva i dati finali dei counter
            if self.counter_data_file:
                try:
                    self.save_counter_data()
                    print(f"[INFO] ✓ Salvati dati finali dei counter")
                except Exception as e:
                    print(f"[ERROR] ✗ Errore salvataggio finale counter: {e}")
                
            # Pulizia
            if hasattr(self.robot, 'client_socket') and self.robot.client_socket:
                self.robot.close()
            
            # Segnala che l'acquisizione è completata
            self.robot_complete.set()

    def monitor_synchronization(self):
        """Monitora la sincronizzazione con dettagli sui timing."""
        print("\n[INFO] === MONITORAGGIO SINCRONIZZAZIONE ===")
        
        # Attendi l'inizio
        while self.acquisition_start_time is None:
            time.sleep(0.1)
        
        print(f"[INFO] Acquisizione iniziata: {datetime.fromtimestamp(self.acquisition_start_time)}")
        print(f"[INFO] Digilent burst: {self.digilent_burst_hz} Hz (1000 samples/burst)")
        
        last_update = time.time()
        while not (self.robot_complete.is_set() and self.digilent_complete.is_set()):
            current_time = time.time()
            
            # Aggiorna ogni secondo
            if current_time - last_update >= 1.0:
                elapsed = current_time - self.acquisition_start_time
                remaining = max(0, self.sync_config['duration'] - elapsed)
                
                # Calcola campioni teorici attesi
                expected_robot_samples = int(elapsed * self.robot_target_hz)
                expected_digilent_bursts = int(elapsed * self.digilent_burst_hz)
                
                #print(f"[INFO] T+{elapsed:.1f}s | Rimanenti: {remaining:.1f}s | "
                      #f"Robot attesi: {expected_robot_samples} | Digilent bursts attesi: {expected_digilent_bursts}")
                
                last_update = current_time
            
            time.sleep(0.1)
        
        total_time = time.time() - self.acquisition_start_time
        print(f"[INFO] === COMPLETATO in {total_time:.2f}s ===")

    def start_synchronized_acquisition(self):
        """Avvia l'acquisizione sincronizzata dei dati."""
        print(f"\n[INFO] Avvio acquisizione sincronizzata con durata {self.sync_config['duration']} secondi")
        print(f"[INFO] I dati saranno salvati in: {self.sync_data_dir}")
        print(f"[INFO] Salvataggio di sicurezza: premere Ctrl+C per salvare ed uscire")
        print(f"[INFO] Parametri Pick Detection:")
        print(f"  - Z basso: {self.real_time_monitor.z_thresholds['low']}mm (±{self.real_time_monitor.z_tolerance}mm)")
        print(f"  - Z alto: {self.real_time_monitor.z_thresholds['high']}mm (±{self.real_time_monitor.z_tolerance}mm)")
        print(f"  - AIO_01 target: {self.real_time_monitor.aio_01_target} (±{self.real_time_monitor.aio_01_tolerance})")
        print(f"  - Soglia forza: {self.real_time_monitor.force_threshold}N")
        print(f"  - Salvataggio automatico: ogni {self.auto_save_interval} tentativi\n")
        
        # Crea i thread per l'acquisizione parallela
        digilent_thread = threading.Thread(target=self.acquire_digilent_data)
        robot_thread = threading.Thread(target=self.acquire_robot_data)
        monitor_thread = threading.Thread(target=self.monitor_synchronization, name="MonitorThread")

        # Avvia il monitoraggio real-time
        self.start_real_time_monitoring()

        # Avvia tutti i thread
        robot_thread.start()
        digilent_thread.start()
        monitor_thread.start()
        
        # Attendi il completamento di tutti i thread
        robot_thread.join()
        digilent_thread.join()
        monitor_thread.join()
        
        print("\n[INFO] Acquisizione sincronizzata completata!")
        return True

    def create_sync_metadata(self):
        """Crea un file di metadati che documenta le informazioni di sincronizzazione."""
        try:
            total_attempts = self.real_time_monitor.pick_counter + self.real_time_monitor.pick_fail_counter
            success_rate = (self.real_time_monitor.pick_counter / total_attempts * 100) if total_attempts > 0 else 0
            
            metadata = {
                'timestamp': self.timestamp,
                'duration': self.sync_config['duration'],
                'pick_statistics': {
                    'successful_picks': self.real_time_monitor.pick_counter,
                    'failed_picks': self.real_time_monitor.pick_fail_counter,
                    'total_attempts': total_attempts,
                    'success_rate_percent': round(success_rate, 2)
                },
                'pick_parameters': {
                    'z_low_threshold': self.real_time_monitor.z_thresholds["low"],
                    'z_high_threshold': self.real_time_monitor.z_thresholds["high"],
                    'z_tolerance': self.real_time_monitor.z_tolerance,
                    'aio_01_target': self.real_time_monitor.aio_01_target,
                    'aio_01_tolerance': self.real_time_monitor.aio_01_tolerance,
                    'force_threshold': self.real_time_monitor.force_threshold
                },
                'files_created': {
                    'robot_data': os.path.basename(self.robot_data_file) if self.robot_data_file else 'not_created',
                    'counter_data': os.path.basename(self.counter_data_file) if self.counter_data_file else 'not_created',
                    'digilent_data': os.path.basename(self.digilent_data_file) if self.digilent_data_file else 'not_created'
                },
                'robot_config': {
                    'ip_address': self.robot_config.get('robot', {}).get('ip_address', 'unknown'),
                    'sampling_delay': self.robot_config.get('sampling', {}).get('fixed_delay', 0.1),
                    'data_file': os.path.basename(self.robot_data_file) if self.robot_data_file else 'unknown'
                },
                'digilent_config': {
                    'sampling_frequency': self.digilent_config.get('acquisition',{}).get('sampling_frequency', 0),
                    'recording_time': self.digilent_config.get('acquisition',{}).get('recording_time_seconds', 0),
                    'channel_active': self.digilent_config.get('acquisition',{}).get('channel_active', 0)
                }
            }
            
            metadata_file = os.path.join(self.sync_data_dir, f"sync_metadata_{self.timestamp}.yaml")
            with open(metadata_file, 'w') as file:
                yaml.dump(metadata, file, default_flow_style=False)
            
            print(f"[INFO] Metadati di sincronizzazione salvati in: {metadata_file}")
            
        except Exception as e:
            print(f"[ERROR] Errore durante la creazione dei metadati di sincronizzazione: {e}")

def main():
    """Funzione principale per l'esecuzione dell'acquisizione sincronizzata."""
    try:
        # Percorsi dei file di configurazione
        robot_config_path = "./settings/robot_settings.yaml"
        digilent_config_path = "./settings/digilent_settings.yaml"
        
        # Controlla gli argomenti della riga di comando
        if len(sys.argv) > 2:
            robot_config_path = sys.argv[1]
            digilent_config_path = sys.argv[2]
        elif len(sys.argv) > 1:
            print("Sono necessari entrambi i percorsi di configurazione o nessuno.")
            print("Utilizzo: python app_synchronized.py [robot_config.yaml digilent_config.yaml]")
            return 1
        
        # Inizializza l'acquisizione sincronizzata
        sync_acquisition = SynchronizedAcquisition(robot_config_path, digilent_config_path)
        
        # Avvia l'acquisizione sincronizzata
        success = sync_acquisition.start_synchronized_acquisition()
        
        if success:
            # Genera i metadati di sincronizzazione
            sync_acquisition.create_sync_metadata()
            
            total_attempts = sync_acquisition.real_time_monitor.pick_counter + sync_acquisition.real_time_monitor.pick_fail_counter
            success_rate = (sync_acquisition.real_time_monitor.pick_counter / total_attempts * 100) if total_attempts > 0 else 0
            
            print("\n[SUCCESS] Acquisizione sincronizzata completata con successo!")
            print(f"[INFO] Statistiche finali:")
            print(f"  - Pick riusciti: {sync_acquisition.real_time_monitor.pick_counter}")
            print(f"  - Pick falliti: {sync_acquisition.real_time_monitor.pick_fail_counter}")
            print(f"  - Tentativi totali: {total_attempts}")
            print(f"  - Tasso di successo: {success_rate:.1f}%")
            print(f"  - Parametri: z({sync_acquisition.real_time_monitor.z_thresholds['low']}→{sync_acquisition.real_time_monitor.z_thresholds['high']}mm), aio={sync_acquisition.real_time_monitor.aio_01_target}, forza≥{sync_acquisition.real_time_monitor.force_threshold}N")
            print(f"  - Intervallo salvataggio automatico: ogni {sync_acquisition.auto_save_interval} tentativi")
        else:
            print("\n[ERROR] Acquisizione sincronizzata fallita.")
            return 1
        
    except Exception as e:
        print(f"\n[ERROR] Errore nell'esecuzione dell'acquisizione sincronizzata: {e}")
        return 1
    
    return 0

if __name__ == "__main__":
    sys.exit(main())