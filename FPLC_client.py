
#!/usr/bin/env python
# -*- coding: utf-8 -*-
'''
FPLC_client_0.5.0 (FPLC_controller) -
create eth0 local network (local server_ip = '192.168.10.1' , local client_ip = '192.168.10.2')
current server_ip and _port settings in main_script line 940 and 941: server_ip = '192.168.10.1', server_port = 5000
create separate eth1 for UWNet server_ip= '128.104.116.140', client_ip='128.104.116.138'

add Blue LED boot_indicator (GPIO20) to device tree
Edit the config.text file: sudo nano /boot/firmware/config.txt
Append this line at the end of the file: 
    # Custom boot indicator LED on GPIO20
    dtoverlay=gpio-led,gpio=20,trigger=default-on,label=boot_indicator
    
systemd file for autostart:
sudo nano /etc/systemd/system/fplc_client.service


[Unit]
Description=FPLC Client Service
After=network.target

[Service]
Type=simple
User=root

WorkingDirectory=/home/sybednar/FPLC_controller/FPLC_interface
ExecStart=/home/sybednar/FPLC_controller/bin/python /home/sybednar/FPLC_controller/FPLC_interface/FPLC_client.py
Restart=on-failure

[Install]
WantedBy=multi-user.target

'''

import os
import socket
import threading
import time
import Adafruit_ADS1x15
import gpiod
import json
from gpiod.line import Direction, Value, Bias
from smbus2 import SMBus
from mv7_valve_controller import MV7ValveController

active_controller = None # for tracking which controller is active "isocratic" or "gradient"
acquisition_started = False

# ---------------- GPIO Control ----------------
class GPIOControl:
    HIGH = Value.ACTIVE
    LOW = Value.INACTIVE

    def __init__(self, chip_name, gpio_configs):
        self.chip_name = chip_name
        self.gpio_configs = gpio_configs
        self.request = {}
        self.setup_gpio()

    def setup_gpio(self):
        for line_num, config in self.gpio_configs.items():
            initial_value = self.HIGH if config.get('initial_state') == 'HIGH' else self.LOW
            line_settings = gpiod.LineSettings(
                direction=config['direction'],
                output_value=initial_value if config['direction'] == Direction.OUTPUT else self.LOW,
                bias=config.get('bias', Bias.DISABLED)
            )
            self.request[line_num] = gpiod.request_lines(
                f"/dev/{self.chip_name}",
                consumer="gpio_control",
                config={line_num: line_settings}
            )

    def set_value(self, line_num, value):
        try:
            self.request[line_num].set_value(line_num, value)
        except PermissionError as e:
            print(f"Permission error: {e}")

    def get_value(self, line_num):
        return self.request[line_num].get_value(line_num)

    def monitor_input(self, line_num):
        value = self.get_value(line_num)
        return "HIGH" if value == self.HIGH else "LOW"

    def clear_gpio(self):
        for line_num, config in self.gpio_configs.items():
            if line_num == 17:  # Skip GPIO17 to avoid activating the valve motor
                continue
            if config['direction'] != Direction.OUTPUT:
                continue  # ver 0.5.9 - input lines can't be driven; this avoided a harmless but
                # noisy PermissionError on every one of them, every shutdown
            self.set_value(line_num, self.LOW)

# ---------------- MCP23017 Control ----------------
class MCP23017:
    def __init__(self, bus, address):
        self.bus = bus
        self.address = address
        self.IODIRA = 0x00# I/O direction register for port A
        self.IODIRB = 0x01# I/O direction register for port B
        self.OLATA = 0x14# Output latch register for port A
        self.OLATB = 0x15# Output latch register for port B
        self.GPPUA = 0x0C# Pull-up resistor config for port A
        self.GPPUB = 0x0D# Pull-up resistor config for port B

        
        # For pump A Set GPA0, GPA1, GPA2 as outputs, GPA7 as inputs
        self.bus.write_byte_data(self.address, self.IODIRA, 0b10000000)
        self.bus.write_byte_data(self.address, self.GPPUA, 0b10000000)     
        self.set_pin_high('A', 0) #initialize GPA0 to HIGH (PumpA inactive wash)
        self.set_pin_high('A', 2) #initialize GPA2 to HIGH (PumpA internal speed control)
        
        # For pump B Set GPA0, GPB1, GPB2 as outputs, GPB3 as input
        self.bus.write_byte_data(self.address, self.IODIRB, 0b11001000)
        self.bus.write_byte_data(self.address, self.GPPUB, 0b11001000)      
        self.set_pin_high('B', 0) #initialize GPB0 to HIGH (PumpB inactive wash)
        self.set_pin_high('B', 2) #initialize GPB2 to HIGH (PumpB internal speed control)

        # For Diverter valve set GPA6 as output
        self.bus.write_byte_data(self.address, self.IODIRA, self.bus.read_byte_data(self.address, self.IODIRA) & ~(1 << 6))


    def set_pin_low(self, port, pin):
        if port == 'A':
            current_value = self.bus.read_byte_data(self.address, self.OLATA)
            new_value = current_value & ~(1 << pin)
            self.bus.write_byte_data(self.address, self.OLATA, new_value)
        elif port == 'B':
            current_value = self.bus.read_byte_data(self.address, self.OLATB)
            new_value = current_value & ~(1 << pin)
            self.bus.write_byte_data(self.address, self.OLATB, new_value)

    def set_pin_high(self, port, pin):
        if port == 'A':
            current_value = self.bus.read_byte_data(self.address, self.OLATA)
            new_value = current_value | (1 << pin)
            self.bus.write_byte_data(self.address, self.OLATA, new_value)
        elif port == 'B':
            current_value = self.bus.read_byte_data(self.address, self.OLATB)
            new_value = current_value | (1 << pin)
            self.bus.write_byte_data(self.address, self.OLATB, new_value)
            
    def read_pin(self, port, pin):
        if port == 'A':
            gpio_state = self.bus.read_byte_data(self.address, 0x12)# GPIOA register
        elif port == 'B':
            gpio_state = self.bus.read_byte_data(self.address, 0x13)# GPIOB register
        else:
            raise ValueError("Invalid port. Use 'A' or 'B'.")
        return (gpio_state >> pin) & 0x01
    
    def clear_all_outputs(self):
        # Set all output pins on both ports to LOW
        self.bus.write_byte_data(self.address, self.OLATA, 0x00)
        self.bus.write_byte_data(self.address, self.OLATB, 0x00)
        print("MCP23017: All outputs cleared (set to LOW)")


# ---------------- Pump Solvent Exchange Control ----------------
class SolventExchangePumps:
    def __init__(self, mcp, sock, valve_controller):
        self.mcp = mcp
        self.sock = sock
        self.valve_controller = valve_controller

        # Define pump configurations
        self.pump_configs = {
            "A": {
                "port": 'A',
                "pin_wash": 0,# GPA0 controls pumpA wash start
                "pin_status": 7, # GPA7 monitors pumpA wash status
                "pin_run": 1# GPA1 controls pumpA run state
            },
            "B": {
                "port": 'B',
                "pin_wash": 0,# GPB0 controls pumpB wash start
                "pin_status": 3, # GPB3 monitors pumpB wash status
                "pin_run": 1# GPB1 controls pumpB run state
            }
        }
        # ver 0.5.5 - which pumps are actually washing right now, shared
        # across every call to start_wash() (not reset per-call), guarded by
        # a lock. This is what lets an overlapping wash request (pumpB asked
        # for while pumpA is still washing) share the valve correctly
        # instead of one call's completion yanking it back to LOAD while the
        # other pump is still mid-wash, and lets a repeat request for a pump
        # that's already washing be rejected instead of spawning a second
        # concurrent monitor thread fighting over the same MCP pins.
        self.washing = set()
        self.lock = threading.Lock()

    def start_wash(self, pump_ids):
        # ver 0.5.5 - hard backstop: refuse to start a wash while an FPLC
        # method is actively running. The GUI already disables this button
        # during a run, but both paths drive the same MCP23017 pump-control
        # pins and the same system valve, so this is cheap insurance against
        # any other way a wash request could still arrive mid-run.
        if active_controller is not None:
            print("Solvent wash rejected: an FPLC run is currently active.")
            try:
                self.sock.sendall(f"WASH_REJECTED_RUN_ACTIVE:{json.dumps(pump_ids)}".encode('utf-8'))
            except socket.error as e:
                print(f"Socket error: {e}")
            return

        with self.lock:
            # ver 0.5.5 - drop any pump already mid-wash instead of starting
            # a second overlapping thread for it.
            new_pumps = [pid for pid in pump_ids if pid not in self.washing]
            skipped = [pid for pid in pump_ids if pid in self.washing]
            if skipped:
                print(f"Solvent wash already in progress for pump(s) {skipped} - ignoring repeat request.")
            if not new_pumps:
                return
            was_idle = not self.washing
            self.washing.update(new_pumps)

        print(f"Starting solvent exchange for pumps: {new_pumps}")

        # Move the valve to WASH only if it isn't already reserved for an
        # overlapping wash on the other pump.
        if was_idle:
            try:
                valve_success = self.valve_controller.move_to_position("WASH")
            except Exception as e:
                print(f"Valve movement error: {e}")
                valve_success = False

            if not valve_success:
                print("Valve failed to reach WASH position. Aborting wash.")
                with self.lock:
                    self.washing.difference_update(new_pumps)
                return
            print("Valve confirmed in WASH position. Proceeding with wash.")

        def monitor_pump(pump_id):
            config = self.pump_configs[pump_id]
            port = config["port"]
            pin_wash = config["pin_wash"]
            pin_status = config["pin_status"]
            pin_run = config["pin_run"]

            # Start wash
            self.mcp.set_pin_high(port, pin_run)# Run mode
            self.mcp.set_pin_low(port, pin_wash)# Activate wash
            print(f"Pump{pump_id} wash started")

            # Wait for wash to complete
            while self.mcp.read_pin(port, pin_wash) == 0:
                if self.mcp.read_pin(port, pin_status) == 1:
                    self.mcp.set_pin_high(port, pin_wash)# Deactivate wash
                    self.mcp.set_pin_low(port, pin_run)# Standby
                    print(f"Pump{pump_id} wash complete")
                    try:
                        self.sock.sendall(f"PUMP_{pump_id}_WASH_COMPLETED".encode('utf-8'))
                    except socket.error as e:
                        print(f"Socket error: {e}")
                    break
                time.sleep(0.5)

            # ver 0.5.5 - only move the valve back to LOAD once NO pump is
            # still washing. Doing this unconditionally at the end of every
            # start_wash() call (the old behavior) could yank the valve back
            # to LOAD the moment THIS pump finished even if the other pump's
            # wash (started in an overlapping call) was still running.
            with self.lock:
                self.washing.discard(pump_id)
                move_to_load = not self.washing
            if move_to_load:
                self.valve_controller.move_to_position("LOAD")
                print("All washes complete. Valve moved to LOAD.")

        # Start a thread for each newly-accepted pump
        for pid in new_pumps:
            threading.Thread(target=monitor_pump, args=(pid,), daemon=True).start()


# ---------------- PumpA Flowrate Controller ----------------
class PumpAFlowrateController:
    def __init__(self, gpio_control, gpio_pinA, sock, mcp, data_acquisition, fraction_collector):
        self.gpio_control = gpio_control
        self.gpio_pinA = gpio_pinA #GPIO13 for PumpA
        self.mcp = mcp
        self.flowrate = 0.0
        self.thread = None
        self.stop_event = threading.Event()
        self.pause_event = threading.Event()
        self.pump_runtime = 0.0
        self.volume_output = 0.0
        self.PumpA_volume_value = 0.0
        self.pause_event.set()
        self.pause_start_time = None
        self.total_pause_duration = 0
        self.last_sent_volume = -0.1
        self.sock = sock
        self.data_acquisition = data_acquisition
        self.fraction_collector = fraction_collector
        self.error_monitor_thread = threading.Thread(target=self.monitor_pump_error, daemon=True)

    def set_flowrate(self, flowrate):
        self.flowrate = flowrate
        
    def set_volume_value(self, volume_value):
        self.PumpA_volume_value = volume_value

    def calculate_period(self):
        frequency = self.flowrate * 18.315
        frequency = max(0, min(frequency, 153))
        return 1.0 / frequency if frequency > 0 else None

    def start(self):
        if self.thread is None or not self.thread.is_alive():
            
            print("Starting PumpA flowrate controller thread")

            self.stop_event.clear()
            self.thread = threading.Thread(target=self.run)
            self.thread.start()
            if not self.error_monitor_thread.is_alive():
                self.error_monitor_thread = threading.Thread(target=self.monitor_pump_error, daemon=True)
                self.error_monitor_thread.start()

    def run(self): 
        start_time = time.time()
        self.pause_start_time = None
        self.total_pause_duration = 0
        while not self.stop_event.is_set():
            self.pause_event.wait()
            period = self.calculate_period()
            if period is None:
                self.gpio_control.set_value(self.gpio_pinA, GPIOControl.LOW)
                time.sleep(0.1)
                continue
            half_period = period / 2.0
            self.gpio_control.set_value(self.gpio_pinA, GPIOControl.HIGH)
            time.sleep(half_period)
            self.gpio_control.set_value(self.gpio_pinA, GPIOControl.LOW)
            time.sleep(half_period)
            #print(f"Toggling GPIO{self.gpio_pinA} at {1/period:.2f} Hz")
            
            # Calculate runtime and volume output
            self.pump_runtime = time.time() - start_time - self.total_pause_duration
            self.volume_output = (self.flowrate/60) * self.pump_runtime
            print(f"Volume Delivered {self.volume_output} ml")
            
            #Send volume update every 1 mL restore line if to not show if data acquisition is NOT running
            current_volume_decile = round(self.volume_output*10) / 10.0
            if current_volume_decile > self.last_sent_volume:
                #if not (self.data_acquisition and self.data_acquisition.thread and self.data_acquisition.thread.is_alive()):
                try:
                    self.sock.sendall(f"PumpA_running {self.volume_output:.2f} ml".encode('utf-8'))
                    self.last_sent_volume = current_volume_decile
                except socket.error as e:
                    print(f"Socket send error (PumpA_running): {e}")
                    
            # Check if volume output has reached the target
            if self.volume_output >= self.PumpA_volume_value:
                print(f"Volume output {self.volume_output:.2f} ml has reached the target {self.PumpA_volume_value:.2f} ml")
                self.mcp.set_pin_low('A', 1)# GPA1 LOW
                self.mcp.set_pin_high('A', 2)# GPA2 HIGH
                self.gpio_control.set_value(self.gpio_pinA, GPIOControl.LOW)# GPIO13 LOW
                
                #Notify GUI
                try:
                    self.sock.sendall("PumpA_stopped".encode('utf-8'))
                except socket.error as e:
                    print(f"Socket send error (PumpA_stopped): {e}")

                #Stop acquisition and fraction collector if running
                if self.data_acquisition and self.data_acquisition.thread and self.data_acquisition.thread.is_alive():
                    self.data_acquisition.stop()
                if self.fraction_collector and self.fraction_collector.thread and self.fraction_collector.thread.is_alive():
                    self.fraction_collector.stop()
                    # ver 0.4.7.5 - fraction_collector.stop() (above) blocks
                    # until its polling thread has fully exited, so nothing
                    # else can be concurrently checking next_trigger_volume
                    # by this point - this single follow-up check is now
                    # safe. Catches a final fraction boundary landing
                    # exactly on this step's end volume, which the
                    # collector's last ~100ms poll could narrowly have
                    # missed. (ver 0.4.7.4 ran this same check BEFORE
                    # stop() instead of after, so it could still race the
                    # collector's own still-alive thread and sometimes
                    # double-fire at the boundary - confirmed in testing on
                    # 2026-12-03: two pulses, #11 and #12, both logged in
                    # the same second at a step-1/step-2 boundary.)
                    self.fraction_collector.check_fraction_volume()
                    self.fraction_collector.stop_fraction_collector()

                # STOP_SAVE_ACQUISITION send removed ver 0.4.6.6 - redundant
                # with the GUI's own PumpA_running-driven completion dispatch,
                # and since acquisition_started now stays True across Continue-
                # chained steps, this used to fire on every step boundary and
                # race the GUI's handle_next_step(), freezing the UI.

                self.stop_event.set()
                self.stop()

                # ver 0.4.6.7 - the final PumpA_running send (the message the
                # GUI uses to advance to the next step) now happens LAST, only
                # after this thread and data_acquisition/fraction_collector are
                # fully torn down. Sending it earlier let the GUI's next
                # RUN_METHOD arrive and call .start() on these objects while
                # their old threads were still technically "alive" mid-
                # shutdown, so the restart silently no-op'd and everything
                # froze at the last reading.
                try:
                    self.sock.sendall(f"PumpA_running {self.PumpA_volume_value:.2f} ml".encode('utf-8'))
                except socket.error as e:
                    print(f"Socket send error (final PumpA_running): {e}")

    def monitor_pump_error(self):
        previous_state = self.gpio_control.monitor_input(24)
        while not self.stop_event.is_set():
            current_state = self.gpio_control.monitor_input(24)
            if previous_state == "LOW" and current_state == "HIGH":
                print("PumpA error detected (GPIO24 HIGH)")
                self.pause()
                if self.data_acquisition:#addded ver 4.6.5
                    self.data_acquisition.pause()
                if self.fraction_collector:#addded ver 4.6.5
                    self.fraction_collector.pause()
                self.fraction_collector.pause_fraction_collector()
                self.send_pump_a_error_notification()

            elif previous_state == "HIGH" and current_state == "LOW":
                print("PumpA error cleared (GPIO24 LOW)")
                self.send_pump_a_error_cleared_notification()
                self.resume()
                if self.data_acquisition:
                    self.data_acquisition.resume()
                if self.fraction_collector:
                    self.fraction_collector.resume()
                self.fraction_collector.resume_fraction_collector()
                
            previous_state = current_state
            time.sleep(0.5)

    def send_pump_a_error_notification(self):
        try:
            self.sock.sendall("PumpA error".encode('utf-8'))
            print("Error notification sent to server")
        except socket.error as e:
            print(f"Socket send error: {e}")

    def send_pump_a_error_cleared_notification(self):
        try:
            self.sock.sendall("PumpA Error has been cleared".encode('utf-8'))
            print("Error cleared notification sent to server")
        except socket.error as e:
            print(f"Socket send error: {e}")

    def pause(self):
        print("PumpA paused")
        self.pause_start_time = time.time()
        self.pause_event.clear()

    def resume(self):
        if self.pause_start_time is not None:
            pause_duration = time.time() - self.pause_start_time
            self.total_pause_duration += pause_duration
            self.pause_start_time = None
        print("PumpA resumed")
        self.pause_event.set()

    def stop(self):
        self.stop_event.set()
        if self.thread is not None and self.thread.is_alive():
            if threading.current_thread() != self.thread:
                self.thread.join()
        self.gpio_control.set_value(self.gpio_pinA, GPIOControl.LOW)
        self.thread = None
        # Reset volume tracking for next run
        self.volume_output = 0.0
        self.last_sent_volume = -0.1


# ---------------- Gradient Flowrate Controller ----------------



class GradientFlowrateController:
    def __init__(self, gpio_control, gpio_pinA, gpio_pinB, sock, mcp, data_acquisition, fraction_collector):
        self.gpio_control = gpio_control
        self.gpio_pinA = gpio_pinA
        self.gpio_pinB = gpio_pinB
        self.sock = sock
        self.mcp = mcp

        self.flowrate = 0.0
        self.total_volume = 0.0
        self.volume_output = 0.0
        self.pumpB_min_percent = 0.0
        self.pumpB_max_percent = 100.0
        self.min_toggle_freq = 0.5

        self.stop_event = threading.Event()
        self.pause_event = threading.Event()
        self.pause_event.set()
        
        self.PumpA_volume_value = 0.0
        self.pause_start_time = None
        self.total_pause_duration = 0

        self.freq_A = 0.0
        self.freq_B = 0.0
        self.last_sent_volume = -0.1

        self.thread = None
        self.thread_A = None
        self.thread_B = None
        
        self.data_acquisition = data_acquisition
        self.fraction_collector = fraction_collector
        self.error_monitor_thread = threading.Thread(target=self.monitor_pump_error, daemon=True)

    def set_gradient_profile(self, min_percent, max_percent):
        self.pumpB_min_percent = min_percent
        self.pumpB_max_percent = max_percent

    def set_flowrate(self, flowrate):
        self.flowrate = flowrate

    def set_volume_value(self, volume_value):
        self.total_volume = volume_value

    def start(self):
        if self.thread is None or not self.thread.is_alive():
            self.stop_event.clear()
            self.thread = threading.Thread(target=self.run)
            self.thread.start()            
            if not self.error_monitor_thread.is_alive():
                self.error_monitor_thread = threading.Thread(target=self.monitor_pump_error, daemon=True)
                self.error_monitor_thread.start()
         
    def run(self):
        print("[Gradient] run() started")
        start_time = time.time()
        self.pause_start_time = None
        self.total_pause_duration = 0
        total_runtime = (self.total_volume / self.flowrate) * 60# seconds           
            
        def toggle_gpio(pin, get_freq, label):
            while not self.stop_event.is_set():
                self.pause_event.wait()
                freq = get_freq()
                print(f"[{label}] Toggling at {freq:.2f} Hz")
                if freq >= self.min_toggle_freq:
                    period = 1.0 / freq
                    self.gpio_control.set_value(pin, GPIOControl.HIGH)
                    time.sleep(period / 2)
                    self.gpio_control.set_value(pin, GPIOControl.LOW)
                    time.sleep(period / 2)
                else:
                    self.gpio_control.set_value(pin, GPIOControl.LOW)
                    time.sleep(0.1)

            print(f"[{label}] Exiting toggle thread.")

        self.thread_A = threading.Thread(target=toggle_gpio, args=(self.gpio_pinA, lambda: self.freq_A, "PumpA"))
        self.thread_B = threading.Thread(target=toggle_gpio, args=(self.gpio_pinB, lambda: self.freq_B, "PumpB"))
        self.thread_A.start()
        self.thread_B.start()

        while not self.stop_event.is_set():
            self.pause_event.wait()
            elapsed = time.time() - start_time - self.total_pause_duration
            if elapsed > total_runtime:
                break

            # Interpolate flowrates
            slope = (self.pumpB_max_percent - self.pumpB_min_percent) / total_runtime
            pumpB_percent = self.pumpB_min_percent + slope * elapsed
            pumpB_flow = self.flowrate * (pumpB_percent / 100.0)
            pumpA_flow = self.flowrate - pumpB_flow

            self.freq_A = min(max(pumpA_flow * 18.315, 0), 153)
            self.freq_B = min(max(pumpB_flow * 18.315, 0), 153)

            self.volume_output = (self.flowrate / 60) * elapsed
            print(f"[Gradient] freq_A: {self.freq_A:.2f} Hz, freq_B: {self.freq_B:.2f} Hz")
            print(f"[Gradient] Volume Delivered: {self.volume_output:.2f} ml")

            self.send_volume_update("Gradient_running", self.volume_output)
                    
            # Check if volume output has reached the target and Stop
            if round(self.volume_output, 2) >= round(self.total_volume, 2): 
                print(f"[Gradient] Target volume {self.total_volume:.2f} ml reached. Stopping pumps.", flush=True)
                self.stop_event.set()
                break

            time.sleep(0.1)
        print("[Gradient] run() exiting.")
        self.stop()

        # ver 0.4.6.7 - final Gradient_running send moved to AFTER self.stop()
        # completes, for the same reason as PumpAFlowrateController above:
        # sending it earlier let the GUI's next RUN_METHOD race this
        # controller's own shutdown and silently no-op the restart.
        try:
            self.sock.sendall(f"Gradient_running {self.total_volume:.2f} ml".encode('utf-8'))
        except socket.error as e:
            print(f"Socket send error (final Gradient_running): {e}")

    def send_volume_update(self, label, volume):
        current_volume_decile = round(volume * 10) / 10.0
        if current_volume_decile > self.last_sent_volume:
            try:
                self.sock.sendall(f"{label} {volume:.2f} ml".encode('utf-8'))
                self.last_sent_volume = current_volume_decile
            except socket.error as e:
                print(f"Socket send error ({label}): {e}")

    def pause(self):
        print("Gradient paused")
        self.pause_start_time = time.time()
        self.pause_event.clear()

    def resume(self):
        if self.pause_start_time is not None:
            pause_duration = time.time() - self.pause_start_time
            self.total_pause_duration += pause_duration
            self.pause_start_time = None
        print("Gradient resumed")
        self.pause_event.set()

    def monitor_pump_error(self):
        prev_a = self.gpio_control.monitor_input(24)
        prev_b = self.gpio_control.monitor_input(25)
        while not self.stop_event.is_set():
            curr_a = self.gpio_control.monitor_input(24)
            curr_b = self.gpio_control.monitor_input(25)

            if prev_a == "LOW" and curr_a == "HIGH":
                print("PumpA error detected (GPIO24 HIGH)")
                self.pause()               
                self.data_acquisition.pause()
                self.fraction_collector.pause()
                self.fraction_collector.pause_fraction_collector()
                self.send_pump_error_notification("PumpA")

            elif prev_a == "HIGH" and curr_a == "LOW":
                print("PumpA error cleared (GPIO24 LOW)")
                self.send_pump_error_cleared_notification("PumpA")
                self.resume()
                self.data_acquisition.resume()
                self.fraction_collector.resume()
                self.fraction_collector.resume_fraction_collector()

            if prev_b == "LOW" and curr_b == "HIGH":
                print("PumpB error detected (GPIO25 HIGH)")
                self.pause()
                self.data_acquisition.pause()
                self.fraction_collector.pause()
                self.fraction_collector.pause_fraction_collector()               
                self.send_pump_error_notification("PumpB")

            elif prev_b == "HIGH" and curr_b == "LOW":
                print("PumpB error cleared (GPIO25 LOW)")
                self.send_pump_error_cleared_notification("PumpB")
                self.resume()
                self.data_acquisition.resume()
                self.fraction_collector.resume()
                self.fraction_collector.resume_fraction_collector()

            prev_a, prev_b = curr_a, curr_b
            time.sleep(0.5)
            
    def send_pump_error_notification(self, pump_id):
        try:
            message = f"{pump_id} error"
            self.sock.sendall(message.encode('utf-8'))
            print(f"Error notification sent to server: {message}")
        except socket.error as e:
            print(f"Socket send error ({pump_id} error): {e}")

    def send_pump_error_cleared_notification(self, pump_id):
        try:
            message = f"{pump_id} Error has been cleared"
            self.sock.sendall(message.encode('utf-8'))
            print(f"Error cleared notification sent to server: {message}")
        except socket.error as e:
            print(f"Socket send error ({pump_id} cleared): {e}")

    def stop(self):
        print("[Gradient] stop() called.")
        self.stop_event.set()
        self.gpio_control.set_value(self.gpio_pinA, GPIOControl.LOW)
        self.gpio_control.set_value(self.gpio_pinB, GPIOControl.LOW)
        self.mcp.set_pin_low('A', 1)
        self.mcp.set_pin_high('A', 2)
        self.mcp.set_pin_low('B', 1)
        self.mcp.set_pin_high('B', 2)
        
        print("[Gradient] Joining toggle threads...")
        if self.thread_A and self.thread_A.is_alive():
            self.thread_A.join()
            print("[Gradient] thread_A joined.")
        if self.thread_B and self.thread_B.is_alive():
            self.thread_B.join()
            print("[Gradient] thread_B joined.")
        if self.thread and self.thread.is_alive() and threading.current_thread() != self.thread:
            self.thread.join()
            print("[Gradient] main thread joined.")
                #Stop acquisition and fraction collector if running
        if self.data_acquisition and self.data_acquisition.thread and self.data_acquisition.thread.is_alive():
            self.data_acquisition.stop()
        if self.fraction_collector and self.fraction_collector.thread and self.fraction_collector.thread.is_alive():
            self.fraction_collector.stop()
            # ver 0.4.7.5 - moved this check to AFTER stop() instead of
            # before (see PumpAFlowrateController.run() for the full
            # explanation) - running it before stop() let it race the
            # collector's own still-alive thread and sometimes double-fire.
            self.fraction_collector.check_fraction_volume()
            self.fraction_collector.stop_fraction_collector()

        # STOP_SAVE_ACQUISITION send removed ver 0.4.6.6 - see
        # PumpAFlowrateController for rationale.

        self.thread = None
        self.volume_output = 0.0
        self.last_sent_volume = -0.1
        print("[Gradient] All threads joined. Shutdown complete.")


# ---------------- Base Thread ----------------
class BaseThread:
    def __init__(self):
        self.pause_event = threading.Event()
        self.stop_event = threading.Event()
        self.thread = None

    def start(self):
        if self.thread is None or not self.thread.is_alive():
            self.thread = threading.Thread(target=self.run)
            self.thread.start()

    def run(self):
        while not self.stop_event.is_set():
            self.pause_event.wait()
            self.perform_task()
            time.sleep(0.1)

    def stop(self):
        self.stop_event.set()
        self.pause_event.set()
        if self.thread is not None and self.thread.is_alive():
            if threading.current_thread() != self.thread:
                self.thread.join()
        self.thread = None

    def pause(self):
        self.pause_event.clear()

    def resume(self):
        self.pause_event.set()

    def perform_task(self):
        raise NotImplementedError("Subclasses should implement this method")

# ---------------- Data Acquisition ----------------
class DataAcquisition(BaseThread):
    def __init__(self, adc, gain, sampling_rate, sock, gpio_monitor):
        super().__init__()
        self.adc = adc
        self.gain = gain
        self.sampling_rate = sampling_rate
        self.sock = sock
        self.gpio_monitor = gpio_monitor
        self.flowrate = 0.0
        self.pause_start_time = None
        self.total_pause_duration = 0
        self.frac_collector_running = False
        self.frac_collector_start_time = None
        self.run_start_time = None  # anchors Elapsed_Time to the whole method
                                     # run, not reset each time this thread, restarts between Continue-chained steps

    def set_flowrate(self, flowrate):
        self.flowrate = flowrate

    def reset_run_clock(self):
        """Call once, at the start of a brand-new method run (Run_Method
        clicked) - never on a per-step restart within an already-running
        Continue-chained method. The caller makes that distinction."""
        self.run_start_time = None
        self.pause_start_time = None
        self.total_pause_duration = 0

    def perform_task(self):
        if self.run_start_time is None:
            self.run_start_time = time.time()
        previous_Frac_Mark_value = 0.0
        while not self.stop_event.is_set():
            self.pause_event.wait()
            try:
                value1 = self.adc.read_adc(0, gain=self.gain)
                value2 = self.adc.read_adc(1, gain=self.gain)
                gpio23_status = self.gpio_monitor.monitor_input(23)
            except Exception as e:
                print(f"ADC read error: {e}")
                continue

            elapsed_time = time.time() - self.run_start_time - self.total_pause_duration
            if active_controller == "isocratic":
                eluate_volume = pump_a_flowrate_controller.volume_output
            elif active_controller == "gradient":
                eluate_volume = gradient_flowrate_controller.volume_output
            else:
                eluate_volume = elapsed_time * (self.flowrate / 60)  # fallback before a run is active

            # Determine Frac_Mark only if fraction collector is running: block modified ver 0.4.6.5
            if self.frac_collector_running:
                if gpio23_status == 'LOW' and previous_Frac_Mark_value == 0.0:
                    Frac_Mark = 1.0
                    previous_Frac_Mark_value = Frac_Mark
                else:
                    Frac_Mark = 0.0
                    previous_Frac_Mark_value = Frac_Mark
            else:
                Frac_Mark = 0.0

            #data = f"{value1},{value2},{elapsed_time},{eluate_volume},{Frac_Mark}" replace this line with following code block
            # Determine pumpB_percent based on active controller
            if active_controller == "gradient":
                # Estimate total runtime from volume and flowrate
                total_volume = gradient_flowrate_controller.total_volume
                flowrate = gradient_flowrate_controller.flowrate
                total_runtime = (total_volume / flowrate) * 60 if flowrate > 0 else 1.0

                slope = (gradient_flowrate_controller.pumpB_max_percent - gradient_flowrate_controller.pumpB_min_percent) / total_runtime
                pumpB_percent = gradient_flowrate_controller.pumpB_min_percent + slope * elapsed_time
            else:
                pumpB_percent = 0.0


            data = f"{value1},{value2},{elapsed_time},{eluate_volume},{Frac_Mark},{pumpB_percent}"
            #code above added 092725           
            
            try:
                self.sock.sendall(data.encode('utf-8'))
            except socket.error as e:
                print(f"Socket send error: {e}")
                break

            print(f"Elapsed_Time: {elapsed_time:.2f} sec, Eluate_Volume: {eluate_volume:.4f} mls, Chan1: {value1}, Chan2: {value2}, GPIO23: {gpio23_status}")
            time.sleep(1 / self.sampling_rate)

    def pause(self):
        self.pause_start_time = time.time()
        self.pause_event.clear()

    def resume(self):
        if self.pause_start_time is not None:
            pause_duration = time.time() - self.pause_start_time
            self.total_pause_duration += pause_duration
            self.pause_start_time = None
        self.pause_event.set()

# ---------------- Fraction Collector ----------------
class FractionCollector(BaseThread):
    def __init__(self, gpio_control, sock, data_acquisition):
        super().__init__()
        self.gpio_control = gpio_control
        self.sock = sock
        self.data_acquisition = data_acquisition
        self.error_detected = False
        self.pins = {
            'operable_in': 5,
            'start_stop': 6,
            'pause_resume': 22,
            'operable_out': 16,
            'error': 26,
            'feed': 18
        }
        self.fraction_volume_ml = 0.0    # 0 = feature off; falls back to today's time-based mode
        self.next_trigger_volume = 0.0
        self.fraction_count = 0

    def perform_task(self):
        self.monitor_error()
        if self.error_detected:
            self.monitor_error_cleared()
        self.check_fraction_volume()

    def set_pin(self, pin_name, value):
        self.gpio_control.set_value(self.pins[pin_name], value)

    def get_pin_status(self, pin_name):
        return self.gpio_control.monitor_input(self.pins[pin_name])

    def print_status(self, pin_name):
        status = self.get_pin_status(pin_name)
        print(f"GPIO{self.pins[pin_name]} status: {status}")

    def monitor_error(self):
        if self.get_pin_status('error') == "LOW":
            print("Fraction Collector ERROR has occurred")
            self.print_status('error')
            self.set_pin('start_stop', GPIOControl.HIGH)
            pump_a_flowrate_controller.pause()
            if self.data_acquisition: #addded ver 0.4.6.5
                self.data_acquisition.pause()
            self.pause()
            self.pause_fraction_collector() #revised ver 0.4.7
            self.send_error_notification()
            self.error_detected = True

    def monitor_error_cleared(self):
        while self.get_pin_status('error') == "LOW":
            time.sleep(1)
        print("Fraction Collector Error has been cleared")
        self.send_error_cleared_notification()
        pump_a_flowrate_controller.resume()
        if self.data_acquisition:
            self.data_acquisition.resume()
        self.resume()
        self.set_pin('start_stop', GPIOControl.LOW)
        self.error_detected = False 
        if self.thread is None or not self.thread.is_alive():
            self.start()
        

    def send_error_notification(self):
        try:
            self.sock.sendall("Fraction Collector error".encode('utf-8'))
            print("Error notification sent to server")
        except socket.error as e:
            print(f"Socket send error: {e}")

    def send_error_cleared_notification(self):
        try:
            self.sock.sendall("Fraction Collector Error has been cleared".encode('utf-8'))
            print("Error cleared notification sent to server")
        except socket.error as e:
            print(f"Socket send error: {e}")

    def start_fraction_collector(self):
        self.set_pin('start_stop', GPIOControl.LOW)
        self.print_status('operable_out')

    def stop_fraction_collector(self):
        if self.get_pin_status('operable_out') == "LOW":
            self.set_pin('start_stop', GPIOControl.HIGH)
            print("Fraction collector stopped")

    def pause_fraction_collector(self):
        if self.get_pin_status('operable_out') == "LOW" and self.get_pin_status('start_stop') == "LOW":
            self.set_pin('pause_resume', GPIOControl.LOW)
            print("Fraction collector paused")

    def resume_fraction_collector(self):
        if (self.get_pin_status('operable_out') == "LOW" and
            self.get_pin_status('start_stop') == "LOW" and
            self.get_pin_status('pause_resume') == "LOW"):
            self.set_pin('pause_resume', GPIOControl.HIGH)
            print("Fraction collector resumed")

    def set_fraction_volume(self, fraction_volume_ml):
        self.fraction_volume_ml = fraction_volume_ml
        self.next_trigger_volume = fraction_volume_ml
        self.fraction_count = 0

    def pulse_feed(self, pulse_width=0.1):
        self.set_pin('feed', GPIOControl.LOW)
        time.sleep(pulse_width)
        self.set_pin('feed', GPIOControl.HIGH)
        self.fraction_count += 1
        print(f"Feed pulse sent - tube advanced, fraction #{self.fraction_count + 1}")
        try:
            self.sock.sendall(f"FRACTION_CHANGED {self.fraction_count}".encode('utf-8'))
        except socket.error as e:
            print(f"Socket send error (FRACTION_CHANGED): {e}")

    def check_fraction_volume(self):
        if self.fraction_volume_ml <= 0:
            return  # feature not armed for this run
        if active_controller == "isocratic":
            current_volume = pump_a_flowrate_controller.volume_output
        elif active_controller == "gradient":
            current_volume = gradient_flowrate_controller.volume_output
        else:
            return
        if current_volume >= self.next_trigger_volume:
            self.pulse_feed()
            self.next_trigger_volume += self.fraction_volume_ml


# ---------------- Error Detection ----------------

class ErrorDetection(BaseThread):
    def __init__(self, gpio_control, error_pins, sock):
        super().__init__()
        self.gpio_control = gpio_control
        self.error_pins = error_pins
        self.sock = sock
        self.error_active = {}      
        self.previous_state = {}


        for pin_name, pin_num in self.error_pins.items():
            state = self.gpio_control.monitor_input(pin_num)
            self.previous_state[pin_name] = state
            if state == "HIGH":
                print(f"[Startup] {pin_name} already in error state (GPIO{pin_num} HIGH)")
                self.handle_error(pin_name)
                
    def perform_task(self):
        for pin_name, pin_num in self.error_pins.items():
            current_state = self.gpio_control.monitor_input(pin_num)
            prev_state = self.previous_state[pin_name]
            print(f"[Debug] {pin_name} GPIO{pin_num} state: {current_state} (prev: {prev_state})")
            # Detect LOW to HIGH transition
            if prev_state == "LOW" and current_state == "HIGH":
                print(f"[ErrorDetection] {pin_name} error has occurred (GPIO{pin_num} HIGH)")
                self.handle_error(pin_name)
            # Detect HIGH to LOW transition
            elif prev_state == "HIGH" and current_state == "LOW":
                print(f"[ErrorDetection] {pin_name} error has cleared (GPIO{pin_num} LOW)")
                self.handle_error_cleared(pin_name)
            # Update previous state
            self.previous_state[pin_name] = current_state

    def handle_error(self, pin_name):
        if pin_name == 'pump_a_error':
            pump_a_flowrate_controller.pause()
            fraction_collector.pause()
            data_acquisition.pause()
            self.send_error_notification(f"{pin_name} occurred")

    def handle_error_cleared(self, pin_name):
        if pin_name == 'pump_a_error':
            pump_a_flowrate_controller.resume()
            fraction_collector.resume()
            data_acquisition.resume()
            self.send_error_cleared_notification(f"{pin_name} cleared")

    def send_error_notification(self, message):
        try:
            self.sock.sendall(f"ERROR: {message}".encode('utf-8'))
            print(f"Sent error notification: {message}")
        except socket.error as e:
            print(f"Socket send error: {e}")

    def send_error_cleared_notification(self, message):
        try:
            self.sock.sendall(f"ERROR_CLEARED: {message}".encode('utf-8'))
            print(f"Sent error cleared notification: {message}")
        except socket.error as e:
            print(f"Socket send error: {e}")

         


# ---------------- Heartbeat handling ----------------
class HeartbeatSender(threading.Thread):
    def __init__(self, sock, gpio_monitor, interval=5):
        super().__init__(daemon=True)
        self.sock = sock
        self.gpio_monitor = gpio_monitor
        self.interval = interval
        self.running = True

    def run(self):
        while self.running:
            try:
                self.sock.sendall("HEARTBEAT".encode('utf-8'))
                print("[Client] Sent HEARTBEAT")
                
                # Blink green LED (GPIO19)
                self.gpio_monitor.set_value(19, GPIOControl.LOW)
                time.sleep(0.1)
                self.gpio_monitor.set_value(19, GPIOControl.HIGH)
                
            except socket.error as e:
                print(f"[Client] Heartbeat send error: {e}")
                self.gpio_monitor.set_value(19, GPIOControl.LOW) #Turn off green LED
                self.gpio_monitor.set_value(21, GPIOControl.HIGH)  # Turn on red indicator LED; lost network connection
                break
            time.sleep(self.interval)

    def stop(self):
        self.running = False

# ---------------- Thread Health Monitor ----------------
def monitor_thread_health(thread, name, interval=10):
    if getattr(thread, '_watchdog_active', False):
        return  # a watchdog for this controller is already running - don't stack another one
    thread._watchdog_active = True

    def monitor():
        while True:
            if not (thread.thread and thread.thread.is_alive()) and not thread.stop_event.is_set():
                print(f"[Monitor] {name} thread is NOT running unexpectedly! Restarting...")
                thread.start()
            time.sleep(interval)  # default 10s between checks
    threading.Thread(target=monitor, daemon=True).start()

# ---------------- Main Script ----------------
if __name__ == '__main__':
    adc = Adafruit_ADS1x15.ADS1115(busnum=1)
    GAIN = 16
    sampling_rate = 10
    server_ip = '192.168.10.1'
    server_port = 5000

    # Connect to server
    while True:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.connect((server_ip, server_port))
            print("Connected to server")                     

            gpio_configs = {
                21: {'direction': Direction.OUTPUT, 'initial_state': 'LOW'},  # Blue Indicator LED; script running
                19: {'direction': Direction.OUTPUT, 'initial_state': 'LOW'},  # Green Indicator LED; Network connected 
                5: {'direction': Direction.OUTPUT, 'initial_state': 'HIGH'},
                6: {'direction': Direction.OUTPUT, 'initial_state': 'HIGH'},
                22: {'direction': Direction.OUTPUT, 'initial_state': 'HIGH'},
                23: {'direction': Direction.INPUT, 'bias': Bias.PULL_UP},
                24: {'direction': Direction.INPUT, 'bias': Bias.PULL_UP}, # PumpA error
                16: {'direction': Direction.INPUT, 'bias': Bias.PULL_UP},
                26: {'direction': Direction.INPUT, 'bias': Bias.PULL_UP},
                17: {'direction': Direction.OUTPUT, 'initial_state': 'LOW'}, # MV7 valve motor start/stop
                13: {'direction': Direction.OUTPUT, 'initial_state': 'LOW'},# PumpA flowrate control
                4: {'direction': Direction.INPUT, 'bias': Bias.PULL_UP},
                27: {'direction': Direction.OUTPUT, 'initial_state': 'LOW'},# MV7 valve rotation
                25: {'direction': Direction.INPUT, 'bias': Bias.PULL_UP}, # PumpB error
                12: {'direction': Direction.OUTPUT, 'initial_state': 'LOW'}, # PumpB flowrate control
                18: {'direction': Direction.OUTPUT, 'initial_state': 'HIGH'}, # Frac200 pin 3 "Feed" - active low, 50ms min pulse (bench-confirmed 2026-11-30)
            }

            gpio_monitor = GPIOControl('gpiochip0', gpio_configs)
            os.system("echo none > /sys/class/leds/boot_indicator/trigger")  # Disable kernel 
            gpio_monitor.set_value(19, GPIOControl.HIGH)  # Turn on Green network connected LED

            gpio_monitor.set_value(5, GPIOControl.LOW)
            # GPIO pin assignments for flowrate control
            gpio_pinA = 13 # GPIO13 for PumpA flowrate control
            gpio_pinB = 12 # GPIO12 for PumpB flowrate control
            

            heartbeat_sender = HeartbeatSender(sock, gpio_monitor)
            heartbeat_sender.start()

            data_acquisition = DataAcquisition(adc, GAIN, sampling_rate, sock, gpio_monitor)
            fraction_collector = FractionCollector(gpio_monitor, sock, data_acquisition)
 
            bus = SMBus(1)
            mcp = MCP23017(bus, 0x21)
            mcp.set_pin_high('A', 0)# Set GPA0 HIGH to keep PumpA wash program inactive at startup
            mcp.set_pin_high('A', 2)# Set GPA2 HIGH sets PumpA speed control to internal
            mcp.set_pin_high('B', 0)# Set GPB0 HIGH to keep PumpB wash program inactive at startup
            mcp.set_pin_high('B', 2)# Set GPB2 HIGH sets PumpB speed control to internal
            mcp.set_pin_low('A', 6) # GPA6 LOW (Diverter valve OFF at startup)

            valve_controller = MV7ValveController(gpio_monitor, mcp, sock)
            solvent_exchange_pumps = SolventExchangePumps(mcp, sock, valve_controller)  # ver 0.5.5 - single persistent instance (was re-created per message, with no memory of a wash already in progress)
            pump_a_flowrate_controller = PumpAFlowrateController(
                gpio_monitor, gpio_pinA, sock, mcp, data_acquisition, fraction_collector
            )
            
            gradient_flowrate_controller = GradientFlowrateController(
                gpio_monitor, gpio_pinA, gpio_pinB, sock, mcp, data_acquisition, fraction_collector
            )
           
            #Define GPIO-based error pins
            error_pins = {'pump_a_error': 24}
                        
            error_detection = ErrorDetection(
                gpio_monitor, error_pins, sock
            )
            error_detection.start()
            monitor_thread_health(error_detection, "ErrorDetection")

            break
        except socket.error:
            print("Client trying to connect to server...")
            time.sleep(2)

    try:
        while True:
            signal = sock.recv(1024).decode('utf-8')

            if not signal:
                # ver 0.5.8 - GUI closed the connection cleanly. Break instead of
                # looping straight back into recv() (which would just return b''
                # again immediately and spin at ~100% CPU forever). Breaking here
                # runs the existing finally: block - stops all threads, clears
                # GPIO, closes sock - for a clean shutdown instead of a silent
                # zombie loop.
                print("Connection closed by server (GUI). Shutting down this client run.")
                break

            if signal.startswith("WASH_PUMPS_JSON:"):
                try:
                    wash_command = json.loads(signal.split(":", 1)[1])
                    pumps = wash_command.get("WASH_PUMPS", [])
                    # ver 0.5.5 - reuse the one persistent SolventExchangePumps
                    # instance (created at startup) so it can track which
                    # pumps are already washing.
                    threading.Thread(target=solvent_exchange_pumps.start_wash, args=(pumps,),
                    daemon=True).start()
                except json.JSONDecodeError as e:
                    print(f"Error decoding WASH_PUMPS_JSON: {e}")

            elif signal == "PAUSE_ADC":
                print("Received PAUSE_ADC signal")
                data_acquisition.pause()
                fraction_collector.pause()
                fraction_collector.pause_fraction_collector()
                pump_a_flowrate_controller.pause()
                gradient_flowrate_controller.pause()

            elif signal == "RESUME_ADC":
                print("Received RESUME_ADC signal")
                data_acquisition.resume()
                fraction_collector.resume()
                fraction_collector.resume_fraction_collector()
                pump_a_flowrate_controller.resume()
                gradient_flowrate_controller.resume()                

            elif signal.startswith("ISOCRATIC_RUN_METHOD_JSON:"):
                try:
                    run_method = json.loads(signal.split(":", 1)[1])

                    # Extract and apply parameters
                    flowrate = float(run_method.get("FLOWRATE", 0))
                    volume = float(run_method.get("VOLUME", 0))
                    valve_position = run_method.get("System_Valve_Position", "LOAD")
                    uv_monitor_type = run_method.get("UV_MONITOR_TYPE", "Pharmacia UV MII")
                    start_pumps = run_method.get("START_PUMPS", False)
                    start_adc = run_method.get("START_ADC", False)
                    start_frac = run_method.get("START_FRAC", False)
                    fraction_volume = float(run_method.get("FRACTION_VOLUME", 0))
                    diverter_valve_state = run_method.get("DIVERTER_VALVE", False)

                    print(f"Received ISOCRATIC_RUN_METHOD_JSON: FLOWRATE={flowrate}, "
                        f"Volume={volume}, Valve={valve_position}, START_PUMPS={start_pumps}, "
                        f"START_ADC={start_adc}, DIVERTER_VALVE={'ON' if diverter_valve_state else 'OFF'}")

                    # Apply flowrate and volume
                    data_acquisition.set_flowrate(flowrate)
                    pump_a_flowrate_controller.set_flowrate(flowrate)
                    pump_a_flowrate_controller.set_volume_value(volume)
                    
                    # Set gain based on monitor type
                    if uv_monitor_type == "Uvcord SII":
                        data_acquisition.gain = 4
                    else:
                        data_acquisition.gain = 16

                    # Move valve and confirm position
                    valve_success = False
                    try:
                        valve_success = valve_controller.move_to_position(valve_position)
                    except Exception as e:
                        print(f"Valve movement error: {e}")

                    #Set diverter valve state
                    if diverter_valve_state == "ON":
                        mcp.set_pin_high('A', 6)
                    else:
                        mcp.set_pin_low('A', 6)

                    # Start pumpA only if valve movement has been successfully completed
                    if start_pumps and valve_success:
                        mcp.set_pin_high('A', 1)# GPA1 HIGH = Run
                        mcp.set_pin_low('A', 2)# GPA2 LOW = Enable external speed control
                        active_controller = "isocratic"
                        pump_a_flowrate_controller.start()
                        monitor_thread_health(pump_a_flowrate_controller, "PumpAFlowrateController")
                    elif start_pumps:
                        print("Valve position not confirmed. PumpA will not start.")
                    
                    # Start ADC and fraction collector revised block ver 0.4.6.5
                    if start_adc:
                        is_new_run = not acquisition_started
                        acquisition_started = True
                        if is_new_run:
                            data_acquisition.reset_run_clock()
                        data_acquisition.stop_event.clear()
                        data_acquisition.resume()
                        data_acquisition.start()
                        monitor_thread_health(data_acquisition, "DataAcquisition")
                        error_detection.start()
                    elif data_acquisition.thread and data_acquisition.thread.is_alive():
                        # This step's Monitor is OFF after an earlier step had it
                        # ON - stop acquisition so this step is excluded from the
                        # saved record (e.g. a wash step after a collection step).
                        data_acquisition.stop()

                    if start_frac:
                        data_acquisition.frac_collector_running = True
                        fraction_collector.stop_event.clear()
                        fraction_collector.resume()
                        fraction_collector.set_fraction_volume(fraction_volume)
                        fraction_collector.start()
                        fraction_collector.start_fraction_collector()
                        monitor_thread_health(fraction_collector, "FractionCollector")


                except json.JSONDecodeError as e:
                    print(f"Error decoding ISOCRATIC_RUN_METHOD_JSON: {e}")
                    
            
            elif signal.startswith("GRADIENT_RUN_METHOD_JSON:"):
                try:
                    run_method = json.loads(signal.split(":", 1)[1])
                    flowrate = float(run_method.get("FLOWRATE", 0))
                    gradient_volume = float(run_method.get("VOLUME", 0))
                    pumpB_min_percent = float(run_method.get("PumpB_min_percent", 0))
                    pumpB_max_percent = float(run_method.get("PumpB_max_percent", 100))
                    valve_position = run_method.get("System_Valve_Position", "LOAD")
                    uv_monitor_type = run_method.get("UV_MONITOR_TYPE", "Pharmacia UV MII")
                    start_pumps = run_method.get("START_PUMPS", False)
                    start_adc = run_method.get("START_ADC", False)
                    start_frac = run_method.get("START_FRAC", False)
                    fraction_volume = float(run_method.get("FRACTION_VOLUME", 0))
                    diverter_valve_state = run_method.get("DIVERTER_VALVE", False)
                    
                    print(f"[Gradient JSON] FLOWRATE={flowrate}, VOLUME={gradient_volume}, "
                        f"PumpB_min={pumpB_min_percent}%, PumpB_max={pumpB_max_percent}%, "
                        f"Valve={valve_position}, START_PUMPS={start_pumps}, START_ADC={start_adc} "
                        f"DIVERTER_VALVE={'ON' if diverter_valve_state else 'OFF'}")

                    # Store parameters for gradient execution
                    data_acquisition.set_flowrate(flowrate)
                    gradient_flowrate_controller.set_flowrate(flowrate)
                    gradient_flowrate_controller.set_volume_value(gradient_volume)
                    gradient_flowrate_controller.set_gradient_profile(pumpB_min_percent, pumpB_max_percent)
                    
                    # Set gain based on monitor type
                    if uv_monitor_type == "Uvcord SII":
                        data_acquisition.gain = 4
                    else:
                        data_acquisition.gain = 16                    

                    # Move valve and confirm position
                    valve_success = False
                    try:
                        valve_success = valve_controller.move_to_position(valve_position)
                    except Exception as e:
                        print(f"Valve movement error: {e}")

                    #Set diverter valve state
                    if diverter_valve_state == "ON":
                        mcp.set_pin_high('A', 6)
                    else:
                        mcp.set_pin_low('A', 6)

                    # Start pumpA and B only if valve movement has been successfully completed
                    if start_pumps and valve_success:
                        # Enable PumpA (external speed control)
                        mcp.set_pin_high('A', 1) # GPA1 HIGH = Run pumpA
                        mcp.set_pin_low('A', 2) # GPA2 LOW = Enable external speed control pumpA
                        # Enable PumpB (external speed control)
                        mcp.set_pin_high('B', 1) # GPB1 HIGH = Run pumpB
                        mcp.set_pin_low('B', 2) # GPB2 LOW = Enable external speed control pumpB
                        active_controller = "gradient"
                        gradient_flowrate_controller.start()
                        monitor_thread_health(gradient_flowrate_controller, "GradientFlowrateController")
                    elif start_pumps:
                        print("Valve position not confirmed. PumpA will not start.")
 
                    
                    # Start ADC and fraction collector revised block ver 0.4.6.5
                    if start_adc:
                        is_new_run = not acquisition_started
                        acquisition_started = True
                        if is_new_run:
                            data_acquisition.reset_run_clock()
                        data_acquisition.stop_event.clear()
                        data_acquisition.resume()
                        data_acquisition.start()
                        monitor_thread_health(data_acquisition, "DataAcquisition")
                        error_detection.start()
                    elif data_acquisition.thread and data_acquisition.thread.is_alive():
                        # This step's Monitor is OFF after an earlier step had it
                        # ON - stop acquisition so this step is excluded from the
                        # saved record (e.g. a wash step after a collection step).
                        data_acquisition.stop()

                    if start_frac:
                        data_acquisition.frac_collector_running = True
                        fraction_collector.stop_event.clear()
                        fraction_collector.resume()
                        fraction_collector.set_fraction_volume(fraction_volume)
                        fraction_collector.start()
                        fraction_collector.start_fraction_collector()
                        monitor_thread_health(fraction_collector, "FractionCollector")
                                                
                except json.JSONDecodeError as e:
                    print(f"Error decoding GRADIENT_RUN_METHOD_JSON: {e}")


            elif signal == "HEARTBEAT":
                error_detection.handle_heartbeat()
                
            elif signal.startswith("METHOD_STOP_JSON:"):
                try:
                    stop_method = json.loads(signal.split(":", 1)[1])
                    if stop_method.get("STOP_PUMPS"):
                        print("Stopping pumps as per METHOD_STOP_JSON")
                        mcp.set_pin_low('A', 1)
                        mcp.set_pin_high('A', 2)
                        mcp.set_pin_low('B', 1)
                        mcp.set_pin_high('B', 2)
                        pump_a_flowrate_controller.stop()
                        gradient_flowrate_controller.stop()
                        active_controller = None  # ver 0.5.8 - this was never reset anywhere after being
                        # set to "isocratic"/"gradient" on run start, so the ver 0.5.5 wash-reject safety
                        # check (active_controller is not None) would permanently refuse all future
                        # solvent washes after the very first run of each power cycle.

                        valve_position = stop_method.get("System_Valve_Position", "LOAD")
                        flowrate = float(stop_method.get("FLOWRATE", 0.0))
                        pumpA_volume = float(stop_method.get("PumpA_Volume", 0.0))
                        pumpB_min = float(stop_method.get("PumpB_min_percent", 0.0))
                        pumpB_max = float(stop_method.get("PumpB_max_percent", 0.0))
                        stop_adc = stop_method.get("STOP_ADC", False)
                        stop_frac = stop_method.get("STOP_FRAC", False)
                        diverter_valve_state = stop_method.get("DIVERTER_VALVE")

                        print(f"Resetting valve to {valve_position}, flowrate to {flowrate}, PumpA volume to {pumpA_volume}")
                        print(f"PumpB gradient stop: Min = {pumpB_min}%, Max = {pumpB_max}%")

                        data_acquisition.set_flowrate(flowrate)
                        pump_a_flowrate_controller.set_flowrate(flowrate)
                        pump_a_flowrate_controller.set_volume_value(pumpA_volume)
                        gradient_flowrate_controller.set_flowrate(flowrate)
                        gradient_flowrate_controller.set_volume_value(pumpA_volume)# reuse same volume
                        
                        mcp.set_pin_low('A', 6) #set default: diverter valve off

                        if stop_adc:
                            acquisition_started = False
                            data_acquisition.stop()
                            error_detection.stop()
                        if stop_frac:
                            data_acquisition.frac_collector_running = False
                            fraction_collector.stop()
                            fraction_collector.stop_fraction_collector()
                            

                        try:
                            valve_controller.move_to_position(valve_position)
                        except Exception as e:
                            print(f"Valve movement error: {e}")
                except json.JSONDecodeError as e:
                    print(f"Error decoding METHOD_STOP_JSON: {e}")
                               
    
    except KeyboardInterrupt:
        print("\nKeyboardInterrupt received. Shutting down gracefully...")

    finally:
        heartbeat_sender.stop()
        data_acquisition.stop()
        fraction_collector.stop()
        fraction_collector.stop_fraction_collector()
        valve_controller.cleanup()
        error_detection.stop()
        gpio_monitor.clear_gpio()
        gpio_monitor.set_value(17, GPIOControl.LOW) # Ensure valve motor stays OFF
        gpio_monitor.set_value(13, GPIOControl.LOW)
        gpio_monitor.set_value(12, GPIOControl.LOW)
        mcp.clear_all_outputs()
        os.system("echo 0 > /sys/class/leds/boot_indicator/brightness")  # ver 0.5.9 - GPIO20 was
        # never one of gpio_monitor's requested lines (not in gpio_configs - it's driven through
        # the kernel LED class, which is why startup used "echo none > .../trigger" to hand control
        # of it to the script rather than requesting it as a gpiod line). The old
        # gpio_monitor.set_value(20, ...) call here looked up self.request[20], which doesn't exist,
        # and crashed with an unhandled KeyError every time this cleanup code actually ran to
        # completion - exactly what today's clean-disconnect test just caught. This writes to the
        # LED's own brightness file instead, matching how it was taken over at startup.
        gpio_monitor.set_value(19, GPIOControl.LOW)  # Turn off green indicator LED
        sock.close()
        