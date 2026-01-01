# ARW to Fujifilm F‑Log LUT Renderer

A small C++17 command-line tool that decodes **Sony .ARW** RAW files with **LibRaw**, converts the image into **Fujifilm F‑Gamut + F‑Log** (using official F‑Log parameters), applies a **3D .cube LUT** via **tetrahedral interpolation**, and writes a final **JPEG**.

It also exports three **16-bit uncompressed TIFF** debug stages so you can inspect the pipeline step-by-step.

---

## ✨ What it does (pipeline overview)

This tool implements the following processing chain:

1. **Decode RAW (.ARW)** using LibRaw  
   - Output: **16-bit**, **linear**, **XYZ** (`output_color = 5`)
   - Camera WB enabled, auto-bright disabled

2. **Chromatic adaptation (Bradford)**  
   - Assumes LibRaw XYZ is **D65**
   - Adapts **D65 → F‑Gamut whitepoint** (D60-ish; from Fujifilm datasheet values)

3. **Convert XYZ → F‑Gamut (linear)**  
   - Builds the matrix from F‑Gamut primaries + whitepoint
   - Inverts to get **XYZ → F‑Gamut**

4. **Encode F‑Log (per channel)**  
   - Uses **F‑Log conversion formula** (official datasheet parameters)

5. **Apply 3D LUT (.cube)**  
   - LUT expected to map **F‑Log/F‑Gamut → display-referred BT.709**
   - Uses **tetrahedral interpolation**

6. **Write output JPEG**  
   - Output is assumed *already display-referred* after the LUT
   - No additional gamma/OETF is applied after LUT

---

## 📦 Output files

Given:
```bash
Sony_ARW_to_Fuji_Lut input.arw look.cube output.jpg
```

You will get:

- `output.jpg` — final rendered image (8-bit)
- `01_xyz_linear.tiff` — stage 1: linear XYZ (debug, 16-bit)
- `02_fgamut_linear.tiff` — stage 2: linear F‑Gamut after white adaptation (debug, 16-bit)
- `03_flog_encoded.tiff` — stage 3: F‑Log encoded (debug, 16-bit)

Note: The debug TIFFs are written as baseline TIFF, RGB, 16-bit, uncompressed, little-endian, single-strip.

## ✅ Requirements

- C++17
- LibRaw
- A 3D .cube LUT (must contain `LUT_3D_SIZE`, not `LUT_1D_SIZE`)

This project vendors `stb_image_write.h` for JPEG writing.

## 🔧 Build (xmake)

The repository uses xmake with LibRaw:

### 1) Install dependencies
- Install xmake
- Install LibRaw (or let xmake fetch it if your environment supports it)

### 2) Build
```bash
xmake f -m release
xmake
```

### 3) Run
```bash
xmake run Sony_ARW_to_Fuji_Lut -- input.arw look.cube output.jpg
```

## 🧪 LUT expectations & common pitfalls

### The LUT must be 3D
If your .cube contains:
- `LUT_1D_SIZE` → the program will error out (by design)
- `LUT_3D_SIZE N` → OK

### Input domain
The code honors:
- `DOMAIN_MIN`
- `DOMAIN_MAX`

and normalizes input accordingly before applying the LUT.

### Color-management assumptions
This tool makes a few explicit assumptions:

- LibRaw output is linear XYZ D65
- Target encoding before LUT is F‑Gamut + F‑Log
- The LUT output is display-referred (e.g., BT.709), so no extra gamma is applied afterwards

If your LUT expects a different input (e.g., F‑LogC, S-Log, ACEScct, etc.), results will look wrong (sometimes artistically wrong, but still wrong).

## 🧠 Notes on implementation details

- Tetrahedral interpolation is used for smoother results than trilinear interpolation.
- A minimal 16-bit TIFF writer is implemented to avoid external image libraries for debug exports.
- The tool prints strong argv/path diagnostics to help catch "wrong binary / wrong working directory" issues.

## 📜 License

- Your code: choose a license (MIT/BSD-2-Clause/etc.)
- stb_image_write.h: public domain / MIT-style (see header)
- LibRaw: see LibRaw licensing terms
>>>>>>> Stashed changes
