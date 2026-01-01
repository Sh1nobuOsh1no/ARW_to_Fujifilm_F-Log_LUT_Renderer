// main.cpp
#include <libraw/libraw.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#if __has_include(<filesystem>)
  #include <filesystem>
  namespace fs = std::filesystem;
#endif

// --------------------
// helpers
// --------------------
static inline float clamp01(float x) { return std::min(1.0f, std::max(0.0f, x)); }

struct Mat3 { float m[3][3]; };

static inline std::array<float,3> mul(const Mat3& A, const std::array<float,3>& v) {
  return {
    A.m[0][0]*v[0] + A.m[0][1]*v[1] + A.m[0][2]*v[2],
    A.m[1][0]*v[0] + A.m[1][1]*v[1] + A.m[1][2]*v[2],
    A.m[2][0]*v[0] + A.m[2][1]*v[1] + A.m[2][2]*v[2],
  };
}

static Mat3 invert3x3(const Mat3& A) {
  const float a00=A.m[0][0], a01=A.m[0][1], a02=A.m[0][2];
  const float a10=A.m[1][0], a11=A.m[1][1], a12=A.m[1][2];
  const float a20=A.m[2][0], a21=A.m[2][1], a22=A.m[2][2];

  float det =
    a00*(a11*a22 - a12*a21) -
    a01*(a10*a22 - a12*a20) +
    a02*(a10*a21 - a11*a20);

  if (std::abs(det) < 1e-12f) throw std::runtime_error("Matrix not invertible");

  float invdet = 1.0f / det;
  Mat3 B{};
  B.m[0][0] =  (a11*a22 - a12*a21)*invdet;
  B.m[0][1] = -(a01*a22 - a02*a21)*invdet;
  B.m[0][2] =  (a01*a12 - a02*a11)*invdet;
  B.m[1][0] = -(a10*a22 - a12*a20)*invdet;
  B.m[1][1] =  (a00*a22 - a02*a20)*invdet;
  B.m[1][2] = -(a00*a12 - a02*a10)*invdet;
  B.m[2][0] =  (a10*a21 - a11*a20)*invdet;
  B.m[2][1] = -(a00*a21 - a01*a20)*invdet;
  B.m[2][2] =  (a00*a11 - a01*a10)*invdet;
  return B;
}

static inline std::array<float,3> xy_to_XYZ_Y1(float x, float y) {
  return { x / y, 1.0f, (1.0f - x - y) / y };
}

// Bradford chromatic adaptation matrix: source white -> target white
static Mat3 bradford_adapt_matrix_xy(float src_x, float src_y, float dst_x, float dst_y) {
  Mat3 M {{
    { 0.8951f,  0.2664f, -0.1614f },
    {-0.7502f,  1.7135f,  0.0367f },
    { 0.0389f, -0.0685f,  1.0296f }
  }};
  Mat3 Minv = invert3x3(M);

  auto Ws = xy_to_XYZ_Y1(src_x, src_y);
  auto Wd = xy_to_XYZ_Y1(dst_x, dst_y);

  auto LMS_s = mul(M, Ws);
  auto LMS_d = mul(M, Wd);

  Mat3 D {{
    { LMS_d[0]/LMS_s[0], 0, 0 },
    { 0, LMS_d[1]/LMS_s[1], 0 },
    { 0, 0, LMS_d[2]/LMS_s[2] }
  }};

  // T = D * M
  Mat3 T{};
  for (int r=0;r<3;++r)
    for (int c=0;c<3;++c)
      T.m[r][c] = D.m[r][r] * M.m[r][c];

  // A = Minv * T
  Mat3 A{};
  for (int r=0;r<3;++r) for (int c=0;c<3;++c) {
    A.m[r][c] = Minv.m[r][0]*T.m[0][c] + Minv.m[r][1]*T.m[1][c] + Minv.m[r][2]*T.m[2][c];
  }
  return A;
}

// Build RGB->XYZ from primaries/whitepoint (xy)
static Mat3 rgb_to_xyz_from_primaries(
    float xr, float yr, float xg, float yg, float xb, float yb,
    float xw, float yw)
{
  auto R = xy_to_XYZ_Y1(xr, yr);
  auto G = xy_to_XYZ_Y1(xg, yg);
  auto B = xy_to_XYZ_Y1(xb, yb);
  auto W = xy_to_XYZ_Y1(xw, yw);

  Mat3 M{};
  // columns are R, G, B in XYZ
  M.m[0][0] = R[0];  M.m[0][1] = G[0];  M.m[0][2] = B[0];
  M.m[1][0] = R[1];  M.m[1][1] = G[1];  M.m[1][2] = B[1];
  M.m[2][0] = R[2];  M.m[2][1] = G[2];  M.m[2][2] = B[2];

  Mat3 Minv = invert3x3(M);
  auto S = mul(Minv, W); // scale factors for columns

  Mat3 Ms{};
  Ms.m[0][0]=M.m[0][0]*S[0]; Ms.m[0][1]=M.m[0][1]*S[1]; Ms.m[0][2]=M.m[0][2]*S[2];
  Ms.m[1][0]=M.m[1][0]*S[0]; Ms.m[1][1]=M.m[1][1]*S[1]; Ms.m[1][2]=M.m[1][2]*S[2];
  Ms.m[2][0]=M.m[2][0]*S[0]; Ms.m[2][1]=M.m[2][1]*S[1]; Ms.m[2][2]=M.m[2][2]*S[2];

  return Ms; // RGB -> XYZ
}

// --------------------
// Minimal Baseline TIFF writer: RGB, 16-bit, uncompressed, little-endian, single-strip
// --------------------
static void write_tiff_rgb16(
    const std::string& path,
    int width, int height,
    const uint16_t* rgb_interleaved) // size = width*height*3
{
  auto write_u16 = [](std::ofstream& out, uint16_t v){
    out.put((char)(v & 0xFF));
    out.put((char)((v >> 8) & 0xFF));
  };
  auto write_u32 = [](std::ofstream& out, uint32_t v){
    out.put((char)(v & 0xFF));
    out.put((char)((v >> 8) & 0xFF));
    out.put((char)((v >> 16) & 0xFF));
    out.put((char)((v >> 24) & 0xFF));
  };

  std::ofstream out(path, std::ios::binary);
  if (!out) throw std::runtime_error("Failed to open TIFF for write: " + path);

  const uint16_t numDirEntries = 12;

  // Header
  out.put('I'); out.put('I');
  write_u16(out, 42);

  const uint32_t ifdOffset = 8;
  const uint32_t ifdSize = 2 + numDirEntries * 12 + 4;

  const uint32_t bitsPerSampleOffset = ifdOffset + ifdSize;
  const uint32_t xResOffset          = bitsPerSampleOffset + 6;
  const uint32_t yResOffset          = xResOffset + 8;
  const uint32_t pixelOffset         = yResOffset + 8;

  const uint32_t bytesPerRow = (uint32_t)width * 3u * 2u;
  const uint32_t stripBytes  = bytesPerRow * (uint32_t)height;

  write_u32(out, ifdOffset);

  out.seekp(ifdOffset, std::ios::beg);
  write_u16(out, numDirEntries);

  auto writeEntry = [&](uint16_t tag, uint16_t type, uint32_t count, uint32_t valueOrOffset){
    write_u16(out, tag);
    write_u16(out, type);
    write_u32(out, count);
    write_u32(out, valueOrOffset);
  };

  // TIFF tags
  writeEntry(256, 4, 1, (uint32_t)width);       // ImageWidth
  writeEntry(257, 4, 1, (uint32_t)height);      // ImageLength
  writeEntry(258, 3, 3, bitsPerSampleOffset);   // BitsPerSample (SHORT[3])
  writeEntry(259, 3, 1, 1);                     // Compression = 1 (none)
  writeEntry(262, 3, 1, 2);                     // Photometric = 2 (RGB)
  writeEntry(273, 4, 1, pixelOffset);           // StripOffsets
  writeEntry(277, 3, 1, 3);                     // SamplesPerPixel
  writeEntry(278, 4, 1, (uint32_t)height);      // RowsPerStrip
  writeEntry(279, 4, 1, stripBytes);            // StripByteCounts
  writeEntry(282, 5, 1, xResOffset);            // XResolution
  writeEntry(283, 5, 1, yResOffset);            // YResolution
  writeEntry(296, 3, 1, 2);                     // ResolutionUnit = inch

  write_u32(out, 0); // next IFD offset

  // BitsPerSample
  out.seekp(bitsPerSampleOffset, std::ios::beg);
  write_u16(out, 16); write_u16(out, 16); write_u16(out, 16);

  // Resolutions: 72/1
  out.seekp(xResOffset, std::ios::beg);
  write_u32(out, 72); write_u32(out, 1);
  out.seekp(yResOffset, std::ios::beg);
  write_u32(out, 72); write_u32(out, 1);

  // Pixel data
  out.seekp(pixelOffset, std::ios::beg);
  out.write(reinterpret_cast<const char*>(rgb_interleaved), (std::streamsize)stripBytes);

  if (!out) throw std::runtime_error("Failed writing TIFF: " + path);
}

static std::vector<uint16_t> pack_rgb16_clamp01(const std::vector<std::array<float,3>>& img, int W, int H) {
  std::vector<uint16_t> out((size_t)W * H * 3);
  for (size_t i=0; i<(size_t)W*H; ++i) {
    float r = clamp01(img[i][0]);
    float g = clamp01(img[i][1]);
    float b = clamp01(img[i][2]);
    out[i*3 + 0] = (uint16_t)std::lround(r * 65535.0f);
    out[i*3 + 1] = (uint16_t)std::lround(g * 65535.0f);
    out[i*3 + 2] = (uint16_t)std::lround(b * 65535.0f);
  }
  return out;
}

// --------------------
// .cube 3D LUT
// --------------------
struct Lut3D {
  int size = 0;
  std::array<float,3> domain_min {0,0,0};
  std::array<float,3> domain_max {1,1,1};
  std::vector<std::array<float,3>> data; // idx = z*N*N + y*N + x
};

static Lut3D load_cube_3d(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("Failed to open cube: " + path);

  Lut3D lut;
  std::string line;
  std::vector<std::array<float,3>> values;

  auto trim = [](std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    size_t b = s.find_last_not_of(" \t\r\n");
    if (a == std::string::npos) { s.clear(); return; }
    s = s.substr(a, b - a + 1);
  };

  int lineno = 0;
  int printed = 0;
  bool saw_size = false;

  while (std::getline(in, line)) {
    ++lineno;

    // strip comments
    auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);

    trim(line);
    if (line.empty()) continue;

    // light diagnostic: show first 30 meaningful lines
    if (printed < 30) {
      std::cerr << "[cube] line " << lineno << ": " << line << "\n";
      ++printed;
    }

    // normalize separators
    for (auto& ch : line) if (ch == '=' || ch == ':') ch = ' ';

    // tokenize
    std::istringstream ss(line);
    std::string key;
    ss >> key;
    if (key.empty()) continue;

    if (key == "LUT_3D_SIZE") {
      int n = 0;
      ss >> n;
      std::cerr << "[cube] FOUND LUT_3D_SIZE at line " << lineno << ": " << n << "\n";
      if (n <= 1) throw std::runtime_error("Bad LUT_3D_SIZE value in cube");
      lut.size = n;
      saw_size = true;
      continue;
    }

    if (key == "LUT_1D_SIZE") {
      int n = 0;
      ss >> n;
      throw std::runtime_error("This .cube is a 1D LUT (LUT_1D_SIZE=" + std::to_string(n) + "), not a 3D LUT.");
    }

    if (key == "DOMAIN_MIN") {
      ss >> lut.domain_min[0] >> lut.domain_min[1] >> lut.domain_min[2];
      continue;
    }

    if (key == "DOMAIN_MAX") {
      ss >> lut.domain_max[0] >> lut.domain_max[1] >> lut.domain_max[2];
      continue;
    }

    // data line?
    {
      std::istringstream ds(line);
      float r,g,b;
      if (ds >> r >> g >> b) values.push_back({r,g,b});
    }
  }

  if (!saw_size || lut.size <= 1) {
    throw std::runtime_error("Invalid LUT_3D_SIZE in cube (not found or <=1): " + path);
  }

  size_t expected = (size_t)lut.size * lut.size * lut.size;
  if (values.size() != expected) {
    throw std::runtime_error(
      "Cube data count mismatch: got " + std::to_string(values.size()) +
      ", expected " + std::to_string(expected) +
      " (LUT_3D_SIZE=" + std::to_string(lut.size) + ")"
    );
  }

  lut.data = std::move(values);
  return lut;
}

static inline const std::array<float,3>& lut_at(const Lut3D& lut, int x, int y, int z) {
  int N = lut.size;
  x = std::clamp(x, 0, N-1);
  y = std::clamp(y, 0, N-1);
  z = std::clamp(z, 0, N-1);
  size_t idx = (size_t)z * N * N + (size_t)y * N + (size_t)x;
  return lut.data[idx];
}

// Tetrahedral interpolation
static std::array<float,3> apply_lut_tetra(const Lut3D& lut, std::array<float,3> rgb) {
  for (int c=0;c<3;++c) {
    float t = (rgb[c] - lut.domain_min[c]) / (lut.domain_max[c] - lut.domain_min[c]);
    rgb[c] = t;
  }

  float r = clamp01(rgb[0]);
  float g = clamp01(rgb[1]);
  float b = clamp01(rgb[2]);

  int N = lut.size;
  float x = r * (N - 1);
  float y = g * (N - 1);
  float z = b * (N - 1);

  int x0 = (int)std::floor(x), y0 = (int)std::floor(y), z0 = (int)std::floor(z);
  int x1 = std::min(x0 + 1, N - 1);
  int y1 = std::min(y0 + 1, N - 1);
  int z1 = std::min(z0 + 1, N - 1);

  float fx = x - x0;
  float fy = y - y0;
  float fz = z - z0;

  auto c000 = lut_at(lut, x0,y0,z0);
  auto c100 = lut_at(lut, x1,y0,z0);
  auto c010 = lut_at(lut, x0,y1,z0);
  auto c001 = lut_at(lut, x0,y0,z1);
  auto c110 = lut_at(lut, x1,y1,z0);
  auto c101 = lut_at(lut, x1,y0,z1);
  auto c011 = lut_at(lut, x0,y1,z1);
  auto c111 = lut_at(lut, x1,y1,z1);

  std::array<float,3> out{0,0,0};

  if (fx >= fy) {
    if (fy >= fz) {
      for (int i=0;i<3;++i)
        out[i] = c000[i] + fx*(c100[i]-c000[i]) + fy*(c110[i]-c100[i]) + fz*(c111[i]-c110[i]);
    } else if (fx >= fz) {
      for (int i=0;i<3;++i)
        out[i] = c000[i] + fx*(c100[i]-c000[i]) + fz*(c101[i]-c100[i]) + fy*(c111[i]-c101[i]);
    } else {
      for (int i=0;i<3;++i)
        out[i] = c000[i] + fz*(c001[i]-c000[i]) + fx*(c101[i]-c001[i]) + fy*(c111[i]-c101[i]);
    }
  } else {
    if (fx >= fz) {
      for (int i=0;i<3;++i)
        out[i] = c000[i] + fy*(c010[i]-c000[i]) + fx*(c110[i]-c010[i]) + fz*(c111[i]-c110[i]);
    } else if (fy >= fz) {
      for (int i=0;i<3;++i)
        out[i] = c000[i] + fy*(c010[i]-c000[i]) + fz*(c011[i]-c010[i]) + fx*(c111[i]-c011[i]);
    } else {
      for (int i=0;i<3;++i)
        out[i] = c000[i] + fz*(c001[i]-c000[i]) + fy*(c011[i]-c001[i]) + fx*(c111[i]-c011[i]);
    }
  }

  return out;
}

// --------------------
// F-Gamut + F-Log (official params from datasheet v1.2)
// --------------------
static Mat3 XYZ_to_FGamut_strict() {
  // F‑Gamut (from F‑Log Data Sheet Ver.1.2)
  const float xr = 0.73470f, yr = 0.26530f;
  const float xg = 0.00000f, yg = 1.00000f;
  const float xb = 0.00000f, yb = -0.07700f;
  const float xw = 0.32168f, yw = 0.33767f;

  Mat3 FGamut_to_XYZ = rgb_to_xyz_from_primaries(
    xr, yr,
    xg, yg,
    xb, yb,
    xw, yw
  );
  return invert3x3(FGamut_to_XYZ); // XYZ -> F‑Gamut
}

static inline float linear_to_flog_strict(float in) {
  // F‑Log conversion formula (Scene Linear Reflection -> F‑Log), datasheet Ver.1.2
  const float a = 0.555556f;
  const float b = 0.009468f;
  const float c = 0.344676f;
  const float d = 0.790453f;
  const float e = 8.735631f;
  const float f = 0.092864f;
  const float cut1 = 0.00089f;

  in = std::max(0.0f, in);

  float out;
  if (in < cut1) out = e * in + f;
  else          out = c * std::log10(a * in + b) + d;

  return clamp01(out);
}

// --------------------
// main
// --------------------
int main(int argc, char** argv) try {
  // Strong argv diagnostics (to catch "running old binary / wrong target")
  std::cerr << "[argc] " << argc << "\n";
  for (int i=0; i<argc; ++i) {
    std::cerr << "[argv[" << i << "]] " << argv[i] << "\n";
  }

  if (argc != 4) {
    std::cerr << "Usage:\n"
              << "  Sony_ARW_to_Fuji_Lut <input.arw> <lut.cube> <output.jpg>\n";
    return 2;
  }

  std::string in_path  = argv[1];
  std::string lut_path = argv[2];
  std::string out_path = argv[3];

#if __has_include(<filesystem>)
  try {
    std::cerr << "[cwd] " << fs::current_path().string() << "\n";
    std::cerr << "[abs] in =" << fs::absolute(in_path).string()  << "\n";
    std::cerr << "[abs] lut=" << fs::absolute(lut_path).string() << "\n";
    std::cerr << "[abs] out=" << fs::absolute(out_path).string() << "\n";
  } catch (...) {}
#endif

  std::cerr << "[paths] in=" << in_path << " lut=" << lut_path << " out=" << out_path << "\n";

  // Load LUT
  Lut3D lut = load_cube_3d(lut_path);
  std::cerr << "Loaded LUT size=" << lut.size << "\n";

  // Decode ARW with LibRaw
  LibRaw raw;
  raw.imgdata.params.output_bps = 16;
  raw.imgdata.params.no_auto_bright = 1;
  raw.imgdata.params.use_camera_wb = 1;
  raw.imgdata.params.gamm[0] = 1.0; // linear
  raw.imgdata.params.gamm[1] = 1.0;
  raw.imgdata.params.output_color = 5; // XYZ (dcraw -o 5)

  int ret = raw.open_file(in_path.c_str());
  if (ret != LIBRAW_SUCCESS) throw std::runtime_error("LibRaw open failed");
  ret = raw.unpack();
  if (ret != LIBRAW_SUCCESS) throw std::runtime_error("LibRaw unpack failed");
  ret = raw.dcraw_process();
  if (ret != LIBRAW_SUCCESS) throw std::runtime_error("LibRaw process failed");

  libraw_processed_image_t* img = raw.dcraw_make_mem_image(&ret);
  if (!img || ret != LIBRAW_SUCCESS) throw std::runtime_error("LibRaw make_mem_image failed");
  if (img->type != LIBRAW_IMAGE_BITMAP || img->colors < 3 || img->bits != 16) {
    LibRaw::dcraw_clear_mem(img);
    throw std::runtime_error("Unexpected LibRaw output format (need 16-bit RGB bitmap / 3ch XYZ)");
  }

  const int W = img->width;
  const int H = img->height;
  const int C = img->colors;
  const uint16_t* src16 = reinterpret_cast<const uint16_t*>(img->data);
  const float inv65535 = 1.0f / 65535.0f;

  std::cerr << "Decoded: " << W << "x" << H << " colors=" << C << "\n";

  // Matrices
  Mat3 XYZ_to_FGamut = XYZ_to_FGamut_strict();

  // Whitepoint adaptation: assume LibRaw XYZ is D65; F‑Gamut is D60-ish (0.32168,0.33767)
  const float D65_x = 0.31270f, D65_y = 0.32900f;
  const float FGW_x = 0.32168f, FGW_y = 0.33767f;
  Mat3 adapt_D65_to_FGW = bradford_adapt_matrix_xy(D65_x, D65_y, FGW_x, FGW_y);

  // Debug stages
  std::vector<std::array<float,3>> stage1_xyz_lin((size_t)W*H);
  std::vector<std::array<float,3>> stage2_fg_lin ((size_t)W*H);
  std::vector<std::array<float,3>> stage3_flog   ((size_t)W*H);

  // Final JPG buffer
  std::vector<uint8_t> out8((size_t)W * H * 3);

  for (int y=0; y<H; ++y) {
    for (int x=0; x<W; ++x) {
      size_t p = (size_t)(y*W + x);

      // 1) XYZ linear (from LibRaw)
      float X = src16[p*C + 0] * inv65535;
      float Y = src16[p*C + 1] * inv65535;
      float Z = src16[p*C + 2] * inv65535;
      stage1_xyz_lin[p] = {X,Y,Z};

      // 2) Adapt D65 -> F‑Gamut white, then XYZ -> F‑Gamut linear
      auto XYZ_adapt = mul(adapt_D65_to_FGW, {X,Y,Z});
      auto fg_lin = mul(XYZ_to_FGamut, XYZ_adapt);
      stage2_fg_lin[p] = fg_lin;

      // 3) F‑Log encode (per channel)
      std::array<float,3> flog = {
        linear_to_flog_strict(fg_lin[0]),
        linear_to_flog_strict(fg_lin[1]),
        linear_to_flog_strict(fg_lin[2])
      };
      stage3_flog[p] = flog;

      // 4) Apply LUT: F‑Log/F‑Gamut -> BT.709 (display-referred)
      auto bt709_disp = apply_lut_tetra(lut, flog);

      // Output is display-referred. Do NOT apply another OETF here.
      float r = clamp01(bt709_disp[0]);
      float g = clamp01(bt709_disp[1]);
      float b = clamp01(bt709_disp[2]);

      out8[p*3 + 0] = (uint8_t)std::lround(r * 255.0f);
      out8[p*3 + 1] = (uint8_t)std::lround(g * 255.0f);
      out8[p*3 + 2] = (uint8_t)std::lround(b * 255.0f);
    }
  }

  // Free LibRaw buffer
  LibRaw::dcraw_clear_mem(img);
  raw.recycle();

  // Export debug TIFFs (16-bit, uncompressed)
  {
    auto t1 = pack_rgb16_clamp01(stage1_xyz_lin, W, H);
    write_tiff_rgb16("01_xyz_linear.tiff", W, H, t1.data());
  }
  {
    auto t2 = pack_rgb16_clamp01(stage2_fg_lin, W, H);
    write_tiff_rgb16("02_fgamut_linear.tiff", W, H, t2.data());
  }
  {
    auto t3 = pack_rgb16_clamp01(stage3_flog, W, H);
    write_tiff_rgb16("03_flog_encoded.tiff", W, H, t3.data());
  }

  // Write final JPG
  if (!stbi_write_jpg(out_path.c_str(), W, H, 3, out8.data(), 95))
    throw std::runtime_error("Failed to write JPG: " + out_path);

  std::cerr << "Wrote: " << out_path << "\n"
            << "Also wrote: 01_xyz_linear.tiff, 02_fgamut_linear.tiff, 03_flog_encoded.tiff\n";
  return 0;

} catch (const std::exception& e) {
  std::cerr << "Error: " << e.what() << "\n";
  return 1;
}
