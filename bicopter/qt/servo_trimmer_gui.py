import sys
from PySide6.QtWidgets import (QLineEdit, QPushButton, QApplication,
    QVBoxLayout, QDialog, QSpinBox, QLabel, QHBoxLayout, QProgressBar)
from PySide6.QtCore import QThread, Signal, Slot

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig

# Override the format method
class VoltageProgressBar(QProgressBar):
    def text(self):
        return f"{self.value()/100.0:.2f}V"

# Create a worker thread class for Crazyflie operations
class CrazyflieWorker(QThread):
    # Define signals to communicate with the main thread
    battery_updated = Signal(float)
    connection_status = Signal(str)
    parameter_updated = Signal(str, str)
    
    def __init__(self, uri):
        super().__init__()
        self.uri = uri
        self.cf = None
        self.running = False
        
    def run(self):
        """This runs in the separate thread"""
        try:
            cflib.crtp.init_drivers()
            self.connection_status.emit("Connecting...")
            
            with SyncCrazyflie(self.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
                self.cf = scf.cf
                self.connection_status.emit("Connected!")
                self.running = True
                
                # Set up battery monitoring
                self.setup_battery_monitoring()
                
                # Keep the thread alive and responsive
                while self.running:
                    self.msleep(100)  # Sleep for 100ms
                    
        except Exception as e:
            self.connection_status.emit(f"Connection failed: {str(e)}")
            
    def setup_battery_monitoring(self):
        """Set up battery level logging"""
        if self.cf:
            # Create a log config for battery
            log_config = LogConfig(name='Battery', period_in_ms=1000)
            log_config.add_variable('pm.vbat', 'float')
            
            # Add callback for battery data
            log_config.data_received_cb.add_callback(self.battery_callback)
            
            # Start logging
            self.cf.log.add_config(log_config)
            log_config.start()
            
    def battery_callback(self, timestamp, data, logconf):
        """Callback for battery data - runs in worker thread"""
        battery_voltage = data['pm.vbat']
        self.battery_updated.emit(battery_voltage)
        
    def set_parameter(self, name, value):
        """Set a parameter on the Crazyflie"""
        if self.cf and self.running:
            self.cf.param.set_value(name, str(value))
            self.parameter_updated.emit(name, str(value))
            
    def stop(self):
        """Stop the worker thread"""
        self.running = False
        self.wait()
        print('Worker stopped.')

class Form(QDialog):

    def __init__(self, parent=None):
        super(Form, self).__init__(parent)
        
        # create the widgets
        self.setWindowTitle("Servo Trimmer")
        
        self.edit_uri = QLineEdit()
        self.edit_uri.setText("radio://0/80/2M/E7E7E7E7B1")
        self.edit_uri.setMinimumWidth(225)
        self.connect_button = QPushButton("Connect")
        self.connect_button.setMinimumWidth(100)
        self.battery_level = VoltageProgressBar()
        self.battery_level.setRange(1400, 1700)  # 14.0V to 17.0V scaled by 10
        self.battery_level.setValue(0)  # Default value
        self.battery_level.setStyleSheet("""
            QProgressBar {
                border: 2px solid grey;
                border-radius: 5px;
                text-align: center;
            }
            QProgressBar::chunk {
                background-color: #05B8CC;
                width: 20px;
            }
            """)
        
        self.left_label = QLabel("Left Servo Trim:")
        self.left_spinbox = QSpinBox()
        self.left_spinbox.setRange(-100, 100)
        self.left_spinbox.setMinimumHeight(60)
        self.left_spinbox.setValue(32)  # Default value
    
        self.right_label = QLabel("Right Servo Trim:")
        self.right_spinbox = QSpinBox()
        self.right_spinbox.setRange(-100, 100)
        self.right_spinbox.setMinimumHeight(60)
        self.right_spinbox.setValue(6)  # Default value
        
        # Initialize worker thread as None - NO CONNECTION YET!
        self.crazyflie_worker = None
        
        # create the layout
        layout = QVBoxLayout()
        
        top_layout = QHBoxLayout()
        top_layout.addWidget(self.edit_uri)
        top_layout.addWidget(self.connect_button)
        top_layout.addWidget(self.battery_level)
        
        buttons_layout = QHBoxLayout()
        
        left_layout = QHBoxLayout()
        left_layout.addWidget(self.left_label)
        left_layout.addWidget(self.left_spinbox)

        right_layout = QHBoxLayout()
        right_layout.addWidget(self.right_label)
        right_layout.addWidget(self.right_spinbox)

        buttons_layout.addLayout(left_layout)
        buttons_layout.addLayout(right_layout)

        layout.addLayout(top_layout)
        layout.addLayout(buttons_layout)

        self.setLayout(layout)
        
        # Connect signals - these work immediately but won't send to Crazyflie until connected
        self.left_spinbox.valueChanged.connect(self.left_spinbox_changed)
        self.right_spinbox.valueChanged.connect(self.right_spinbox_changed)
        self.connect_button.clicked.connect(self.connect_to_crazyflie)
        self.battery_level.valueChanged.connect(self.update_battery_color)

    def left_spinbox_changed(self):
        value = self.left_spinbox.value()
        # print(f"Left servo: {value}")
        # Only send to Crazyflie if connected
        if self.crazyflie_worker and self.crazyflie_worker.isRunning():
            self.crazyflie_worker.set_parameter('powerDist.leftServoTrim', value)

    def right_spinbox_changed(self):
        value = self.right_spinbox.value()
        # print(f"Right servo: {value}")
        # Only send to Crazyflie if connected
        if self.crazyflie_worker and self.crazyflie_worker.isRunning():
            self.crazyflie_worker.set_parameter('powerDist.rightServoTrim', value)
        
    def connect_to_crazyflie(self):
        uri = self.edit_uri.text()
        
        if self.crazyflie_worker and self.crazyflie_worker.isRunning():
            # If already connected, stop the worker
            self.crazyflie_worker.stop()
            print("Disconnected from Crazyflie.")
            self.connect_button.setText("Connect")
            self.connect_button.setEnabled(True)
            self.update_battery_color(0)
            return

        
        print(f"Connecting to {uri}...")
        
        # Create and start new worker thread
        self.crazyflie_worker = CrazyflieWorker(uri)
        
        # Connect worker signals to main thread slots
        self.crazyflie_worker.battery_updated.connect(self.update_battery_level)
        self.crazyflie_worker.connection_status.connect(self.update_connection_status)
        self.crazyflie_worker.parameter_updated.connect(self.parameter_updated)
        
        # Start the worker thread
        self.crazyflie_worker.start()
        
        # Update UI
        self.connect_button.setText("Connecting...")
        self.connect_button.setEnabled(False)

    @Slot(float)
    def update_battery_level(self, voltage):
        """Slot called when battery level is updated from worker thread"""
        self.battery_level.setValue(round(voltage*100))
        self.update_battery_color(voltage)
        # print(f"Battery: {voltage:.2f}V")
        
    @Slot(str)
    def update_connection_status(self, status):
        """Slot called when connection status changes"""
        print(f"Connection status: {status}")
        if "Connected" in status:
            self.connect_button.setText("Disconnect")
            self.connect_button.setEnabled(True)
            # Send current servo values to Crazyflie
            self.left_spinbox_changed()
            self.right_spinbox_changed()
        elif "failed" in status:
            self.connect_button.setText("Connect")
            self.connect_button.setEnabled(True)
            self.battery_level.setValue(0)
            
    @Slot(str, str)
    def parameter_updated(self, name, value):
        """Slot called when a parameter is updated"""
        print(f"Parameter {name} set to {value}")
        
    def update_battery_color(self, voltage):
        
        if voltage > 15.5:
            color = "#4CAF50"  # Green
        elif voltage > 14.8:
            color = "#FF9800"  # Orange
        elif voltage > 1.0:
            color = "#F44336"  # Red
        else:
            color = "#9E9E9E" # Grey
        
        self.battery_level.setStyleSheet(f"""
            QProgressBar {{
                border: 2px solid grey;
                border-radius: 5px;
                text-align: center;
            }}
            QProgressBar::chunk {{
                background-color: {color};
                width: 20px;
            }}
        """)
        
    def closeEvent(self, event):
        """Clean up when closing the application"""
        if self.crazyflie_worker and self.crazyflie_worker.isRunning():
            self.crazyflie_worker.stop()
        event.accept()
        
if __name__ == '__main__':
    # Create the Qt Application
    app = QApplication(sys.argv)
    # Create and show the form
    form = Form()
    form.show()
    # Run the main Qt loop
    sys.exit(app.exec())