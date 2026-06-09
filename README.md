# libfprint-focaltech-0xc652

An open-source `libfprint` driver for the FocalTech `2808:c652` fingerprint reader, commonly found on Nimo PC N179 laptops and similar hardware.

This driver replaces the traditional NBIS Bozorth3 minutiae-matching pipeline with a custom OpenCV-based SIFT matching pipeline, mirroring the vendor's proprietary matching logic to overcome the physical limitations of the sensor.

---

## The Zero-Score Problem & Driver Architecture

Standard `libfprint` drivers rely on the NIST Biometric Image Software (NBIS) suite, which uses `mindtct` for minutiae detection and `bozorth3` for template matching. These tools were designed for 500 DPI optical fingerprint scanners (producing images around 512x512 pixels).

The FocalTech `2808:c652` sensor has a tiny press area, capturing images of only **64x80 pixels**. As a result:
- The stock NBIS minutiae detection fails to find a sufficient number of stable minutiae.
- Verification attempts consistently return a match score of `0`, making authentication impossible.

### Vendor Insights (from Reverse Engineering)
Static analysis of the vendor library (`libfprint-2.so.2.0.0`) revealed that the vendor does **not** use NBIS for its primary verification path. Instead, they use a custom multi-scale feature matching algorithm (`FtGetMfsFeatures` / `FtGetMfbFeatures` and `FtVerifyTwoTemplate`) combined with RANSAC geometric alignment. 

Our driver mimics this strategy by using **OpenCV SIFT** keypoint matching, enabling robust verification on a small sensor.

---

## Image Processing & Verification Pipeline

When a user places their finger on the sensor, the driver performs the following steps:

```
Raw Frame (10246 bytes) -> Extract 16-bit ADC values -> 10x Bicubic Resize (640x800)
                                                                |
                                                                v
   Contrast CLAHE <- Min-Max Normalize <- Gray Mean Subtraction <- Bilateral Filter
         |
         v
SIFT Feature Extraction -> KNN Matcher + Lowe's Ratio Test -> RANSAC Homography -> Verification
```

### 1. Preprocessing Pipeline (`preprocess_16bit`)
- **Data Acquisition**: Reads raw 10246-byte USB frames, extracting the 16-bit little-endian pixels (which contain 10-bit ADC intensity data).
- **Upscaling (10x)**: The native `64x80` image is upscaled to `640x800` using bicubic interpolation. This scale-space expansion is crucial to provide a sufficiently large coordinate space for standard SIFT feature detectors.
- **Bilateral Filtering**: Applies an edge-preserving bilateral filter (`d=7`, `sigmaColor=50`). This reduces high-frequency sensor noise without blurring the boundaries of the fingerprint ridges.
- **Gray Mean Subtraction (GMS)**: A box filter (`ksize=31`) is applied to extract the background illumination, which is then subtracted from the image. This removes slow-varying spatial intensity gradients caused by finger pressure variations.
- **Min-Max Normalization**: Linearly stretches pixel values to span the full `0-255` range, ensuring high contrast.
- **CLAHE (Contrast Limited Adaptive Histogram Equalization)**: Enhances local ridge-valley contrast block-by-block (`clipLimit=4.0`, `tileGridSize=8x8`), compensating for uneven finger contact.

### 2. Feature Extraction (`extract_sift`)
- Keypoints and descriptors are extracted using the **SIFT (Scale-Invariant Feature Transform)** algorithm. SIFT is scale and rotation invariant, making it ideal for varying finger angles and alignment during authentication.

### 3. Matching & Verification (`match_sift`)
- **KNN Matching**: A Brute-Force Matcher finds the nearest neighbors between the probe image descriptors and enrolled template descriptors.
- **Lowe's Ratio Test**: Discards ambiguous matches by checking if the closest match distance is less than `0.8` times the distance of the second closest match.
- **RANSAC Geometric Verification**: Fits a homography matrix between the matched keypoints using RANSAC (with a threshold of `5.0`). This ensures that matching keypoints follow a consistent spatial transformation (i.e., they form a coherent fingerprint pattern rather than random matches).
- **Scoring**: The final score is the count of RANSAC inliers. A match is successful if the score meets or exceeds the threshold of `13`.

---

## File Structure

- [libfprint/drivers/focaltech_c652.cpp](file:///home/samiran/fprint/build/libfprint-focaltech-0xc652/libfprint/drivers/focaltech_c652.cpp): USB state machine commands, device interaction (status check, prepare, trigger capture, request image), and `libfprint` enrollment/verification logic.
- [libfprint/drivers/focaltech_sift_matcher.cpp](file:///home/samiran/fprint/build/libfprint-focaltech-0xc652/libfprint/drivers/focaltech_sift_matcher.cpp): Implementations of `preprocess_16bit`, SIFT feature extraction, RANSAC alignment matching, and template serialization.
- [libfprint/drivers/focaltech_sift_matcher.h](file:///home/samiran/fprint/build/libfprint-focaltech-0xc652/libfprint/drivers/focaltech_sift_matcher.h): Structures and signatures for the SIFT matching framework.
- [focaltech_test.py](file:///home/samiran/fprint/build/libfprint-focaltech-0xc652/focaltech_test.py): Python utility script to perform continuous 16-bit PGM captures directly via PyUSB, saving them locally for analysis.

---

## Building and Installing

### Prerequisites
Make sure you have the required development headers and libraries installed. On Debian/Ubuntu:

```bash
sudo apt install libopencv-dev libgusb-dev meson ninja-build
```

### Build Steps

To build the driver inside `libfprint`:

1. Clone `libfprint`:
   ```bash
   git clone https://gitlab.freedesktop.org/libfprint/libfprint.git
   ```

2. Copy this repository's files directly into the `libfprint` source directory:
   ```bash
   cp -r libfprint-focaltech-0xc652/* libfprint/
   ```

3. Configure the build using Meson:
   ```bash
   cd libfprint
   meson setup builddir -Ddrivers=focaltech_c652
   ```

4. Compile:
   ```bash
   cd builddir
   ninja
   ```

5. Test the binaries:
   ```bash
   # Run the verify or enroll examples
   sudo ./examples/enroll
   sudo ./examples/verify
   ```

## Python Test Script Usage

You can also run the Python script to test raw sensor communication and capture frames to disk:

```bash
sudo python focaltech_test.py
```
This script polls for finger presence, triggers the sensor upon contact, and saves the resulting 16-bit PGM frames to `/home/samiran/fprint/traces/images/16bit/`.
