# BirdCam

A live Wi-Fi camera for watching a pet bird, on the **Freenove ESP32-S3 WROOM CAM**.

**Install:** https://proxyproto66-boop.github.io/birdcam (Chrome or Edge, board plugged in by USB). The page flashes it and then asks for your Wi-Fi.

**Watch:** http://birdcam.local on any phone or computer on your Wi-Fi.

- Smooth live video (about 20–30 fps at 640×480), snapshots, full screen
- Picture settings on the page (size, quality, brightness, contrast, colour, flip), remembered after a restart
- `http://birdcam.local/capture` gives one still photo, for the DeskCYD and other gadgets
- Reconnects to Wi-Fi by itself; if it can't, it opens the hotspot **BirdCam-Setup** to pick a network from your phone
- Only one live viewer at a time (the board can't send the stream to more)

Firmware: `firmware/BirdCam/BirdCam.ino`. Every change is compiled by GitHub Actions and published to the install page.
