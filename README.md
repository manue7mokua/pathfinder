# Bison Vision — UAV Perception Pipeline

## Overview

This repository contains the perception pipeline for ArUco Marker and YOLO Object Detection. It is highly optimized and runs completely on edge hardware, utilizing the **BrainChip AKD1000 Neuromorphic PCIe Processor** for neural network inference alongside a Raspberry Pi 5 CSI camera.

---

## 🌐 Moving to a New WiFi Network (For the New User)

Because you are taking this Raspberry Pi physically to your own house/work, **it will not automatically connect to your WiFi**, and therefore you cannot SSH into it immediately.

**First Time Setup (Without a Monitor!):**

1. Remove the SSD/SD Card from the Raspberry Pi and plug it directly into your laptop via a USB adapter.
2. Open the drive that pops up on your computer (it is usually named `system-boot` or `boot`). It works on Windows, Mac, and Linux.
3. Inside that drive, find and open the file named `**network-config`** in any simple text editor (like Notepad or TextEdit).
4. Look for the `wifis:` section near the bottom. Replace `"TopFloorBoss"` with your own WiFi actual network name (SSID).
5. Replace the long password string below it with your actual WiFi password. *(Be careful to keep the quotes around both the name and password, and don't break the indentation!)*
6. Save the file, safely eject the SSD, and put it back into the Raspberry Pi.
7. Plug the Pi into power. On boot, Ubuntu will automatically apply those credentials and connect to your WiFi!
8. Because you won't know the exact IP address your router hands it, SSH into it via its hostname: `ssh natsuam@natsuam.local`

---

## 💻 Connecting via SSH

The Raspberry Pi is securely connected to the local WiFi network. You can access it directly from your laptop via SSH.

```bash
# Using local IP address (Recommended on current WiFi)
ssh natsuam@10.0.0.105

# Or via hostname if mDNS/Bonjour is supported on your network
ssh natsuam@natsuam.local

# Password: Question9@
```

---

## 📁 Core Directory & Required Files

Everything you need to interact with is located in the GStreamer package directory. When you SSH in, immediately navigate here:

```bash
cd "/home/natsuam/Bison_Vision/Deep Perception/gstreamer_package_v1.2/gstreamer_package_v1.2"
```

### The 3 Critical Files:

1. `**Makefile**`
  The "master controller" script. It contains the logic for building the GStreamer pipeline and has an embedded Python script (`gpiozero` listener) that parses detections over UDP (Port 5000) and triggers the LED attached to **GPIO Pin 4**.
2. `**yolov2_config.json`**
  The YOLO model configuration file. **Important:** This has been explicitly configured to `num_classes: 1` ("marker") and `confidence_threshold: 0.1` to correctly parse our latest trained 1-class model bounds.
3. `**yolov2_akida.bin`** *(Located in `~/Bison_Vision/YOLO_training_output/`)*
  This is the finalized, compiled Neural Network that the PCIe bus flashes directly onto the AKD1000 hardware chip at runtime.

---

## 🚀 How to Run Object Detection

The pipeline runs simultaneously: ArUco corner-detection via the CPU OpenCV, and YOLO bounding-box detection via the physical AKD1000 chip.

Ensure you specify the correct `ARUCO_DICT` number that matches whatever physical ArUco marker you've printed! If the physical paper doesn't match the dictionary, OpenCV will ignore it.

### **Command 1: Default 6x6 Marker**

If using a standard **6x6** marker (specifically the `6x6_50` dictionary):

```bash
make aruco-led
```

*(This commands defaults to `ARUCO_DICT=8`)*

### **Command 2: Testing with 4x4 Marker**

If you pull up a 4x4 marker (e.g., from `https://chev.me/arucogen/`, selecting `4x4, 50`):

```bash
make aruco-led ARUCO_DICT=0
```

### **Command 3: Testing without AKida Inference (Lighter CPU)**

If you just want to test if the camera and ArUco markers are working without flashing the PCIe hardware model:

```bash
make aruco-only ARUCO_DICT=0
```

*(Note: If you plug in a USB webcam instead of the Pi CSI ribbon camera, simply add `-usb` to the target, e.g., `make aruco-led-usb`)*

---

## 🛠 Useful Commands / Troubleshooting

- **Verify PCIe Chip:** `make test-akida` (Checks if the Pi sees the AKD1000 hardware at `/dev/akida0` and flashes the model natively to memory).
- **Check Dependencies:** `make check-deps` (Confirms all GStreamer plugins like `visionaruco` and `akidainference` are correctly registered in the system path).
- **Modify YOLO labels:** If you retrain the YOLO model to identify more than 1 class, you **MUST** update `"num_classes": X` in `yolov2_config.json`, otherwise the bounding box geometry will corrupt upon decoding.

