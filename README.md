# Wired IMU OpenVR Driver

This project builds `driver_simpletrackers.dll`, an OpenVR driver that accepts
the UDP stream from the ESP8266 firmware in the sibling `openvr-tracker`
repository. The driver creates only the generic trackers announced in the
firmware handshake, so a three-sensor rig creates three SteamVR trackers and a
five-sensor rig creates five.

## Configuration

`simpletrackers/tracker_config.json` is copied into the packaged driver
directory. Update `wearer_height_m` and assign each mux channel used by the
wearer to one of `chest`, `left_wrist`, `right_wrist`, `left_foot`, or
`right_foot`. The mapping is used only by the position solver. SteamVR still
sees generic trackers, and the wearer chooses their application-facing tracker
roles through SteamVR's tracker manager.

Press `F8` while holding a T-pose after all configured trackers are connected.
Hold the pose for two seconds. This captures sensor mounting offsets and resets
the inferred pose origin. Driver logs report calibration success or the channel
that was missing samples.

## Windows test sequence

1. Build the driver with CMake and Visual Studio, then install the generated
   `simpletrackers` driver directory as an external SteamVR driver.
2. Flash the ESP8266 sketch and confirm its serial monitor lists each detected
   mux channel.
3. Start SteamVR and confirm the driver log reports the handshake and one
   generic tracker for every active channel.
4. Assign SteamVR tracker roles manually, press `F8` during a T-pose, then
   verify chest rotation, wrist movement, foot lift, stepping, Wi-Fi restart,
   and disconnect handling.

The driver uses bounded inertial position estimates. Planted-foot detection
zeros velocity and corrects the floor position, but it cannot match the
room-scale positional accuracy of lighthouse or camera tracking.
