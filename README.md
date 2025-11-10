# Surfboard Simulator (Surfboard_GUI_V2)

This repository contains the Surfboard Simulator GUI (Surfboard_GUI_V2). The application provides a multi‑page Tkinter interface to view and convert IMU data, configure geometric parameters, and drive a simulator either from recorded IMU files (VR mode) or live IMU streams from a mobile device (Handy mode). It also integrates a small REST API for VR playback control.

This README explains the main pages of the GUI, how to run the application and step‑by‑step instructions for the VR and Handy modes including common mistakes and troubleshooting tips.

## Prerequisites
- Python 3.8+
- Required Python packages (examples): numpy, matplotlib, pillow (PIL), requests, pyserial (if using serial Arduino), tkinter (usually included with Python)
- Windows: network utilities (ping) used by the GUI
- Optional: an Arduino / ESP32 endpoint for actuator control

## Quick start
1. Install dependencies (example):
   - `pip install numpy matplotlib pillow requests pyserial` or `pip install requirements.txt`
2. Navigate to central server folder:
    - `cd .\IMU_Server\` (Windows)
3. Run the GUI:
   - `python Surfboard_GUI_V2.py`
4. The main window opens with a Main Menu. From there navigate to the Editor, Configuration, VR Mode or Handy Mode.

## Project layout (relevant)
- `Surfboard_GUI_V2.py` — main GUI and logic
- `config/` — JSON configuration files (created at runtime)
- `images/` — illustrative images referenced by configuration
- `config_handler.py` — functions for configuration
- `log_proxy.py` — multi log proxy to log VR Mode and Handy Mode thread safe
- `python_rest_api.py` — REST API to connect Unity (VR) with Python

## GUI-Pages

### 1) Main Menu
- **Overview**: Launch point that leads to the four functional pages: Editor, Configuration, VR Mode and Handy Mode.
- **Use**: Click a tile to open the corresponding page. Use "Beenden" (Quit) to close the app.

### 2) Editor Page
- **Purpose**: Load raw IMU recording files (BIN or CSV), crop, resample, compute Roll/Pitch/Yaw (PRY) and preview results. Export processed clips to `.imu.npz`.
- **Main features**:
  - Choose a raw input file (.bin / .csv).
  - Set sampling rate, start/end times, target export rate and clip name.
  - Preview—clip and downsample before converting.
  - Convert: computes PRY using a complementary filter and caches results for saving.
  - Save: writes a compressed `.imu.npz` with sample matrix and metadata.
- **Notes**:
  - Input CSV files must have six columns in the expected order: Accel X,Y,Z and Gyro X,Y,Z (gyro in deg/s).
  - BIN files expect float32 little-endian groups of 6 values per sample.

### 3) Configuration Page
- **Purpose**: View and edit geometry parameters used for actuator calculations (MpMa, MaA, MpP, L_init) and select a reference image for the GUI.
- **Use**:
  - Edit values, click Save. Values are persisted to `config/simulator.json`.
  - After saving, the program notifies that a restart is required to apply globals.
- **Notes**:
  - Always keep a backup of the configuration if you change mechanical parameters. Currently there is a backup for the default configuration in `coonfig\default.json`.
  - The image file path may be absolute or relative to the script folder.

### 4) VR Mode
- **Purpose**: Play back recorded IMU "caches" (preprocessed `.imu.npz` files) and simulate actuator output without requiring a live IMU stream.
- **Typical workflow**:
  1. Start the application and open VR Mode.
  2. Choose the IMU folder containing `.imu.npz` files. The list shows available caches.
  3. Unity (or the REST API) can instruct the GUI about which file to play — a small REST API inside the app handles that. The app also has a local VR playback that reads cache time stamps and drives actuator computation.
  4. Start playback in Unity (or via REST). The GUI will step through the cache according to playback time and update VR-specific labels and plot.
  5. If you have an Arduino/actuator connected, ensure the connection is established (ethernet or serial) before expecting physical motion.
- **Step‑by‑step to get working**:
  - Configure Arduino connection type and address/port in the VR panel.
  - Click "Mit Arduino verbinden" (Connect to Arduino) to make the connection.
  - Select the IMU folder and the cache file (or let Unity select it via REST hook).
  - Start playback from Unity (or via REST call). The GUI will begin updating its VR cache player.
- **Common mistakes and errors (VR Mode)**:
  - No Arduino connection: playback will run but actuator commands will be skipped. The VR log will warn: "Unity plays but no Arduino connection — actuation skipped."
  - Wrong cache format: the player expects a (N,11) matrix inside the `.imu.npz` with a time column and PRY columns. Invalid caches will be ignored.
  - Unity still playing when trying to reset: the VR reset action refuses while Unity indicates "playing" (prevents inconsistent state).
  - Ping/timeouts for Ethernet Arduinos: if ping fails the GUI may mark the Arduino as unavailable; you can still proceed but actuation will be disabled.
- **Troubleshooting**:
  - Check the VR log for REST messages and warnings.
  - Confirm the `.imu.npz` metadata and shape with a small Python snippet or numpy.load to inspect `data.shape`.
  - If you expect actuation but nothing moves: verify Arduino connectivity (ethernet/serial), and check that `URL_SEND` vs direct socket mode matches your device.

### 5) Handy Mode
- **Purpose**: Run a TCP server that accepts live IMU JSON frames (from a phone app) and immediately calculates actuator outputs and optional Arduino commands.
- **Typical workflow**:
  1. Open Handy Mode.
  2. Ensure the server IP and port are correct (the GUI shows local IP).
  3. Configure Arduino connection (serial or ethernet) and click "Mit Arduino verbinden" if physical actuation is desired.
  4. Click "Server starten" to open the TCP server and listen for incoming IMU JSON data (from the mobile app).
  5. The phone application should connect to the server IP:PORT and send JSON frames with sensors named as configured (ACCELEROMETER, GYROSCOPE, ORIENTATION_SENSOR).
  6. Incoming frames are processed and GUI labels/plot are updated. If Arduino is connected, commands are sent.
- **Step‑by‑step usage**:
  - Set the server port in the Handy panel and click “Port aktualisieren” to update the server port variable.
  - Configure connection type and Arduino parameters, attempt a connection with "Mit Arduino verbinden".
  - Click "Server starten". The app listens; the log shows "Server started" and any new client connects will be reported.
  - On the phone use the free Application "HyperIMU" from the PlayStore
- **HyperIMU**:
  - Needed sensors:
    1. Accelerometer (currently: lsm6do Accelerometer Non-wakeup)
    2. Gyroscope (currently: lsm6do Gyroscope Non-wakeup)
    3. Orientation (currentyl: Orientation Sensor)
  - Settings:
    1. Data type: JSON
    2. Sampling rate (ms): 500
    3. Server IP Adress: Listed on the Handy-Page
    4. Server Port number: Listed on the Handy-Page
    5. Prequel Packet: On
    6. Stay awake: On (optional)
- **Common mistakes and errors (Handy Mode)**:
  - Server already running: trying to start again will show a warning.
  - Wrong sensor JSON keys: the phone JSON must include the keys used by the script (default constants are visible in the source). If keys do not match, processed values will be defaults (zeros) and actuator commands will be wrong.
  - Port blocked by firewall: the server will not accept incoming connections if OS firewall blocks the chosen port.
  - Arduino not connected or misconfigured: GUI will continue to show data but no actuation occurs. The log shows connection warnings.
  - TCP framing: client must send full JSON frames; partial packets or different encoding may cause JSONDecodeError.
- **Troubleshooting**:
  - Check the Handy log for JSON decode errors or connection resets.
  - Use a simple TCP client or netcat to test sending a sample JSON to the server to isolate phone-side issues.
  - Ensure the phone and GUI host are on the same network and the server IP displayed by the GUI is reachable from the phone.
  - If values look rotated/wrong, inspect the mapping of orientation array indices to Roll/Pitch/Yaw in the code — some phone apps use different ordering conventions.

## Extras
- **Arduino**:
    - Latest Arduino script is stored under `\Arduino\Ueberarbeitetes_Programm_Motor_controller_2.ino`
    - Test scripts for the ethernet connection between computer and arduino are in the same folder
- **Backup**:
    - Backup files of all the old scripts (Matlab, Arduino and Python) are stored  under `\old`.
    - Attention: These scripts are not compatible with the current GUI!

## Safety and operational notes
- Actuators can be dangerous: always start without actuators connected or with limited velocity settings for initial tests.
- The GUI clamps angles and actuator outputs to configured bounds — still double‑check values before commanding real hardware.

## Development notes
- Configuration files are stored under `config/` (e.g. `simulator.json`).
- The Editor converts raw IMU streams into a compact `.imu.npz` format used by VR playback.
- REST API and hooks are installed at startup to allow external control (Unity).