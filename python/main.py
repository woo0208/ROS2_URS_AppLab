"""radar-ros2 App entry point (UNO Q Linux side). App Lab requires it; it only keeps the App running.

The MCU sketch scans on its own and serves each completed scan over the Arduino Router (URS RPC:
urs_radar_scan / urs_radar_read). The board-side ROS 2 C++ node (board/, Docker) reads it and
publishes /scan over Wi-Fi/DDS to the external PC. No data passes through this Python process
(same pattern as PROJECT01's App).
"""

from arduino.app_utils import App

App.run()
