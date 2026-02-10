///|/ Copyright (c) Prusa Research 2024
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
///|/ GOO file format implementation based on Elegoo GOO Format Spec V1.2
///|/
#include "GOO.hpp"

#include <boost/algorithm/string/replace.hpp>
#include <boost/log/trivial.hpp>
#include <fstream>
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <exception>
#include <iterator>
#include <map>
#include <vector>
#include <cassert>
#include <cstdio>
#include <ctime>

#include "libslic3r/GCode/ThumbnailData.hpp"
#include "libslic3r/SLA/RasterBase.hpp"
#include "libslic3r/SLAPrint.hpp"
#include "LocalesUtils.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/libslic3r.h"

// GOO format constants per official spec
#define GOO_VERSION "V3.0"
#define GOO_MAGIC_TAG "\x07\x00\x00\x00\x44\x4C\x50\x00"  // 8 bytes
#define GOO_DELIMITER "\x0D\x0A"  // CRLF
#define GOO_ENDING "\x00\x00\x00\x07\x00\x00\x00\x44\x4C\x50\x00"  // 11 bytes

// Preview sizes
#define GOO_SMALL_PREVIEW_W 116
#define GOO_SMALL_PREVIEW_H 116
#define GOO_BIG_PREVIEW_W 290
#define GOO_BIG_PREVIEW_H 290

// RLE magic
#define GOO_RLE_MAGIC 0x55

// Layer size estimate for buffer reservation
#define GOO_LAYER_SIZE_ESTIMATE (32 * 1024)

// Configuration keys from material notes
#define CFG_LIFT_DISTANCE "LIFT_DISTANCE"
#define CFG_LIFT_SPEED "LIFT_SPEED"
#define CFG_RETRACT_SPEED "RETRACT_SPEED"
#define CFG_DELAY_BEFORE_EXPOSURE "DELAY_BEFORE_EXPOSURE"
#define CFG_BOTTOM_LIFT_DISTANCE "BOTTOM_LIFT_DISTANCE"
#define CFG_BOTTOM_LIFT_SPEED "BOTTOM_LIFT_SPEED"
#define CFG_BOTTOM_RETRACT_SPEED "BOTTOM_RETRACT_SPEED"

namespace Slic3r {

// GOO RLE Encoder following the official specification
// Chunk types (bits [7:6]):
//   00 = 0x00 pixels (black)
//   01 = grayscale value 0x01-0xFE (value follows byte0)
//   10 = difference encoding
//   11 = 0xFF pixels (white)
// Length encoding (bits [5:4]):
//   00 = 4-bit length in byte0[3:0]
//   01 = 12-bit length: byte1[7:0] + byte0[3:0]
//   10 = 20-bit length: byte1[7:0] + byte2[7:0] + byte0[3:0]
//   11 = 28-bit length: byte1[7:0] + byte2[7:0] + byte3[7:0] + byte0[3:0]

struct GOORLERasterEncoder
{
    sla::EncodedRaster operator()(const void *ptr,
                                  size_t      w,
                                  size_t      h,
                                  size_t      num_components)
    {
        std::vector<uint8_t> dst;
        auto size = w * h * num_components;
        dst.reserve(size / 2);

        const uint8_t *src = reinterpret_cast<const uint8_t *>(ptr);
        const uint8_t *src_end = src + size;

        while (src < src_end) {
            uint8_t pixel = *src;
            size_t run_length = 1;

            // Count consecutive identical pixels
            while (src + run_length < src_end &&
                   src[run_length] == pixel &&
                   run_length < 0x0FFFFFFF) {
                run_length++;
            }

            if (pixel == 0x00) {
                // Black pixels: type 00
                encode_run(dst, 0x00, run_length);
            } else if (pixel == 0xFF) {
                // White pixels: type 11
                encode_run(dst, 0xC0, run_length);
            } else {
                // Grayscale: type 01 - encode with gray value
                encode_gray_run(dst, pixel, run_length);
            }

            src += run_length;
        }

        return sla::EncodedRaster(std::move(dst), "goo");
    }

private:
    // Encode black (type 00) or white (type 11) runs
    // Length encoding per GOO spec:
    //   12-bit: length = (byte1 << 4) | byte0[3:0]
    //   20-bit: length = (byte1 << 12) | (byte2 << 4) | byte0[3:0]
    //   28-bit: length = (byte1 << 20) | (byte2 << 12) | (byte3 << 4) | byte0[3:0]
    void encode_run(std::vector<uint8_t> &dst, uint8_t type_bits, size_t length)
    {
        while (length > 0) {
            if (length <= 0x0F) {
                // 4-bit length: byte0[3:0] = length
                dst.push_back(type_bits | 0x00 | static_cast<uint8_t>(length & 0x0F));
                length = 0;
            } else if (length <= 0x0FFF) {
                // 12-bit length
                size_t chunk = std::min(length, static_cast<size_t>(0x0FFF));
                dst.push_back(type_bits | 0x10 | static_cast<uint8_t>(chunk & 0x0F));
                dst.push_back(static_cast<uint8_t>((chunk >> 4) & 0xFF));
                length -= chunk;
            } else if (length <= 0x0FFFFF) {
                // 20-bit length
                size_t chunk = std::min(length, static_cast<size_t>(0x0FFFFF));
                dst.push_back(type_bits | 0x20 | static_cast<uint8_t>(chunk & 0x0F));
                dst.push_back(static_cast<uint8_t>((chunk >> 12) & 0xFF));
                dst.push_back(static_cast<uint8_t>((chunk >> 4) & 0xFF));
                length -= chunk;
            } else {
                // 28-bit length
                size_t chunk = std::min(length, static_cast<size_t>(0x0FFFFFFF));
                dst.push_back(type_bits | 0x30 | static_cast<uint8_t>(chunk & 0x0F));
                dst.push_back(static_cast<uint8_t>((chunk >> 20) & 0xFF));
                dst.push_back(static_cast<uint8_t>((chunk >> 12) & 0xFF));
                dst.push_back(static_cast<uint8_t>((chunk >> 4) & 0xFF));
                length -= chunk;
            }
        }
    }

    // Encode grayscale runs (type 01)
    // Gray value comes immediately after byte0, then length bytes
    // Per GOO spec example: 0x75|0xaa|0xbb|0xcc|0x15 = gray 0xaa, length 0xBBCC155
    void encode_gray_run(std::vector<uint8_t> &dst, uint8_t gray, size_t length)
    {
        while (length > 0) {
            if (length <= 0x0F) {
                // 4-bit: byte0, gray
                dst.push_back(0x40 | 0x00 | static_cast<uint8_t>(length & 0x0F));
                dst.push_back(gray);
                length = 0;
            } else if (length <= 0x0FFF) {
                // 12-bit: byte0, gray, len_high
                size_t chunk = std::min(length, static_cast<size_t>(0x0FFF));
                dst.push_back(0x40 | 0x10 | static_cast<uint8_t>(chunk & 0x0F));
                dst.push_back(gray);
                dst.push_back(static_cast<uint8_t>((chunk >> 4) & 0xFF));
                length -= chunk;
            } else if (length <= 0x0FFFFF) {
                // 20-bit: byte0, gray, len_high, len_mid
                size_t chunk = std::min(length, static_cast<size_t>(0x0FFFFF));
                dst.push_back(0x40 | 0x20 | static_cast<uint8_t>(chunk & 0x0F));
                dst.push_back(gray);
                dst.push_back(static_cast<uint8_t>((chunk >> 12) & 0xFF));
                dst.push_back(static_cast<uint8_t>((chunk >> 4) & 0xFF));
                length -= chunk;
            } else {
                // 28-bit: byte0, gray, len_high, len_mid, len_low
                size_t chunk = std::min(length, static_cast<size_t>(0x0FFFFFFF));
                dst.push_back(0x40 | 0x30 | static_cast<uint8_t>(chunk & 0x0F));
                dst.push_back(gray);
                dst.push_back(static_cast<uint8_t>((chunk >> 20) & 0xFF));
                dst.push_back(static_cast<uint8_t>((chunk >> 12) & 0xFF));
                dst.push_back(static_cast<uint8_t>((chunk >> 4) & 0xFF));
                length -= chunk;
            }
        }
    }
};

using ConfMap = std::map<std::string, std::string>;

// Config definition for GOO format
class GOOFormatConfigDef : public ConfigDef
{
public:
    GOOFormatConfigDef()
    {
        add(CFG_LIFT_DISTANCE, coFloat);
        add(CFG_LIFT_SPEED, coFloat);
        add(CFG_RETRACT_SPEED, coFloat);
        add(CFG_DELAY_BEFORE_EXPOSURE, coFloat);
        add(CFG_BOTTOM_LIFT_DISTANCE, coFloat);
        add(CFG_BOTTOM_LIFT_SPEED, coFloat);
        add(CFG_BOTTOM_RETRACT_SPEED, coFloat);
    }
};

class GOOFormatDynamicConfig : public DynamicConfig
{
public:
    GOOFormatDynamicConfig() {};
    const ConfigDef *def() const override { return &config_def; }

private:
    GOOFormatConfigDef config_def;
};

namespace {

float get_cfg_value_f(const DynamicConfig &cfg,
                      const std::string   &key,
                      const float         &def = 0.f)
{
    if (cfg.has(key)) {
        if (auto opt = cfg.option(key))
            return opt->getFloat();
    }
    return def;
}

int get_cfg_value_i(const DynamicConfig &cfg,
                    const std::string   &key,
                    const int           &def = 0)
{
    if (cfg.has(key)) {
        if (auto opt = cfg.option(key))
            return opt->getInt();
    }
    return def;
}

bool get_cfg_value_b(const DynamicConfig &cfg,
                     const std::string   &key,
                     const bool          &def = false)
{
    if (cfg.has(key)) {
        if (auto opt = cfg.option(key))
            return opt->getBool();
    }
    return def;
}

template<class T> void crop_value(T &val, T val_min, T val_max)
{
    if (val < val_min) {
        val = val_min;
    } else if (val > val_max) {
        val = val_max;
    }
}

// Big-endian write helpers (GOO uses big-endian per spec)
void write_bytes(std::ofstream &out, const void *data, size_t len)
{
    out.write(reinterpret_cast<const char*>(data), len);
}

void write_u8(std::ofstream &out, uint8_t val)
{
    out.write(reinterpret_cast<const char*>(&val), 1);
}

void write_u16_be(std::ofstream &out, uint16_t val)
{
    uint8_t bytes[2];
    bytes[0] = (val >> 8) & 0xFF;
    bytes[1] = val & 0xFF;
    out.write(reinterpret_cast<const char*>(bytes), 2);
}

void write_u32_be(std::ofstream &out, uint32_t val)
{
    uint8_t bytes[4];
    bytes[0] = (val >> 24) & 0xFF;
    bytes[1] = (val >> 16) & 0xFF;
    bytes[2] = (val >> 8) & 0xFF;
    bytes[3] = val & 0xFF;
    out.write(reinterpret_cast<const char*>(bytes), 4);
}

void write_float_be(std::ofstream &out, float val)
{
    uint32_t *f = reinterpret_cast<uint32_t*>(&val);
    write_u32_be(out, *f);
}

void write_bool(std::ofstream &out, bool val)
{
    uint8_t b = val ? 1 : 0;
    write_u8(out, b);
}

void write_string(std::ofstream &out, const char* str, size_t max_len)
{
    size_t len = std::strlen(str);
    if (len > max_len) len = max_len;
    out.write(str, len);
    // Pad with zeros
    for (size_t i = len; i < max_len; i++) {
        char zero = 0;
        out.write(&zero, 1);
    }
}

void write_delimiter(std::ofstream &out)
{
    write_u8(out, 0x0D);
    write_u8(out, 0x0A);
}

// Convert thumbnail to RGB565 big-endian format
void convert_thumbnail_rgb565_be(const ThumbnailData &thumb,
                                  std::vector<uint8_t> &output,
                                  uint32_t target_w, uint32_t target_h)
{
    output.resize(target_w * target_h * 2);
    std::memset(output.data(), 0, output.size());

    if (thumb.pixels.empty()) return;

    size_t thumb_w = thumb.width;
    size_t thumb_h = thumb.height;

    for (uint32_t y = 0; y < target_h; y++) {
        for (uint32_t x = 0; x < target_w; x++) {
            // Map target coordinates to source coordinates
            size_t src_x = (x * thumb_w) / target_w;
            size_t src_y = (y * thumb_h) / target_h;

            // Thumbnail pixels are stored bottom-to-top in PrusaSlicer
            size_t src_y_flipped = thumb_h - 1 - src_y;
            size_t src_idx = (src_y_flipped * thumb_w + src_x) * 4;

            if (src_idx + 3 < thumb.pixels.size()) {
                uint8_t r = thumb.pixels[src_idx + 0];
                uint8_t g = thumb.pixels[src_idx + 1];
                uint8_t b = thumb.pixels[src_idx + 2];

                // Convert to RGB565: RRRRR GGGGGG BBBBB
                uint16_t rgb565 = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);

                // Write as big-endian
                size_t dst_idx = (y * target_w + x) * 2;
                output[dst_idx + 0] = (rgb565 >> 8) & 0xFF;
                output[dst_idx + 1] = rgb565 & 0xFF;
            }
        }
    }
}

// Calculate RLE checksum: sum of all bytes (excluding magic 0x55)
uint8_t calc_checksum(const uint8_t *data, size_t len)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return ~sum;  // Negated sum
}

} // namespace

std::unique_ptr<sla::RasterBase> GOOArchive::create_raster() const
{
    sla::Resolution     res;
    sla::PixelDim       pxdim;
    std::array<bool, 2> mirror;

    double w  = m_cfg.display_width.getFloat();
    double h  = m_cfg.display_height.getFloat();
    auto   pw = size_t(m_cfg.display_pixels_x.getInt());
    auto   ph = size_t(m_cfg.display_pixels_y.getInt());

    mirror[X] = m_cfg.display_mirror_x.getBool();
    mirror[Y] = m_cfg.display_mirror_y.getBool();

    auto                         ro = m_cfg.display_orientation.getInt();
    sla::RasterBase::Orientation orientation =
        ro == sla::RasterBase::roPortrait ? sla::RasterBase::roPortrait :
                                            sla::RasterBase::roLandscape;

    if (orientation == sla::RasterBase::roPortrait) {
        std::swap(w, h);
        std::swap(pw, ph);
    }

    res   = sla::Resolution{pw, ph};
    pxdim = sla::PixelDim{w / pw, h / ph};
    sla::RasterBase::Trafo tr{orientation, mirror};

    double gamma = m_cfg.gamma_correction.getFloat();

    return sla::create_raster_grayscale_aa(res, pxdim, gamma, tr);
}

sla::RasterEncoder GOOArchive::get_encoder() const
{
    return GOORLERasterEncoder{};
}

void GOOArchive::export_print(const std::string     fname,
                              const SLAPrint       &print,
                              const ThumbnailsList &thumbnails,
                              const std::string    &/*projectname*/)
{
    CNumericLocalesSetter locales_setter;

    uint32_t layer_count = static_cast<uint32_t>(m_layers.size());

    auto        &cfg     = print.full_print_config();
    auto         mat_opt = cfg.option("material_notes");
    std::string  mnotes  = mat_opt ? cfg.option("material_notes")->serialize() : "";

    Slic3r::GOOFormatDynamicConfig mat_cfg;
    SLAPrintStatistics             stats = print.print_statistics();

    boost::replace_all(mnotes, "\\n", "\n");
    boost::replace_all(mnotes, "\\r", "\r");
    mat_cfg.load_from_ini_string(mnotes,
                                 ForwardCompatibilitySubstitutionRule::Enable);

    // Prepare preview images
    std::vector<uint8_t> small_preview_data;
    std::vector<uint8_t> big_preview_data;

    ThumbnailData small_thumb, big_thumb;
    for (const auto &thumb : thumbnails) {
        if (small_thumb.pixels.empty()) {
            small_thumb = thumb;
        } else if (big_thumb.pixels.empty()) {
            big_thumb = thumb;
        }
    }
    if (big_thumb.pixels.empty() && !small_thumb.pixels.empty()) {
        big_thumb = small_thumb;
    }

    convert_thumbnail_rgb565_be(small_thumb, small_preview_data,
                                 GOO_SMALL_PREVIEW_W, GOO_SMALL_PREVIEW_H);
    convert_thumbnail_rgb565_be(big_thumb, big_preview_data,
                                 GOO_BIG_PREVIEW_W, GOO_BIG_PREVIEW_H);

    // Get config values
    float layer_height = get_cfg_value_f(cfg, "layer_height");
    float initial_layer_height = get_cfg_value_f(cfg, "initial_layer_height");
    float exposure_time = get_cfg_value_f(cfg, "exposure_time");
    float bottom_exposure_time = get_cfg_value_f(cfg, "initial_exposure_time");
    uint32_t bottom_layers = get_cfg_value_i(cfg, "faded_layers");
    if (bottom_layers > layer_count) bottom_layers = layer_count;

    // Get base config values for resolution and platform
    auto cfg_res_x = get_cfg_value_i(cfg, "display_pixels_x");
    auto cfg_res_y = get_cfg_value_i(cfg, "display_pixels_y");
    float cfg_platform_x = get_cfg_value_f(cfg, "display_width");
    float cfg_platform_y = get_cfg_value_f(cfg, "display_height");

    // Check orientation and swap if needed (must match create_raster() logic)
    auto ro = get_cfg_value_i(cfg, "display_orientation");
    bool is_portrait = (ro == sla::RasterBase::roPortrait);

    uint16_t res_x, res_y;
    float platform_x, platform_y;
    if (is_portrait) {
        // Swap dimensions for portrait mode (same as create_raster)
        res_x = static_cast<uint16_t>(cfg_res_y);
        res_y = static_cast<uint16_t>(cfg_res_x);
        platform_x = cfg_platform_y;
        platform_y = cfg_platform_x;
    } else {
        res_x = static_cast<uint16_t>(cfg_res_x);
        res_y = static_cast<uint16_t>(cfg_res_y);
        platform_x = cfg_platform_x;
        platform_y = cfg_platform_y;
    }

    // GOO format expects fixed mirror values (X_mirror=0, Y_mirror=1)
    // The Trafo in create_raster() already handles internal mirroring,
    // so the header should write the expected GOO format values
    bool mirror_x = false;
    bool mirror_y = true;

    // Debug logging for header verification
    BOOST_LOG_TRIVIAL(info) << "GOO Export: orientation=" << ro
        << " is_portrait=" << is_portrait
        << " res_x=" << res_x << " res_y=" << res_y
        << " platform_x=" << platform_x << " platform_y=" << platform_y
        << " pixel_x=" << (platform_x/res_x) << " pixel_y=" << (platform_y/res_y)
        << " mirror_x=" << mirror_x << " mirror_y=" << mirror_y;

    float platform_z = get_cfg_value_f(cfg, "max_print_height");
    if (platform_z == 0.f) platform_z = 200.0f;

    // Lift/retract from material notes (speeds in mm/s, need to convert to mm/min)
    float lift_distance = get_cfg_value_f(mat_cfg, CFG_LIFT_DISTANCE, 8.0f);
    float lift_speed = get_cfg_value_f(mat_cfg, CFG_LIFT_SPEED, 2.0f) * 60.0f;  // mm/min
    float retract_speed = get_cfg_value_f(mat_cfg, CFG_RETRACT_SPEED, 3.0f) * 60.0f;

    float bottom_lift_distance = get_cfg_value_f(mat_cfg, CFG_BOTTOM_LIFT_DISTANCE, lift_distance);
    float bottom_lift_speed = get_cfg_value_f(mat_cfg, CFG_BOTTOM_LIFT_SPEED, lift_speed / 60.0f) * 60.0f;
    float bottom_retract_speed = get_cfg_value_f(mat_cfg, CFG_BOTTOM_RETRACT_SPEED, retract_speed / 60.0f) * 60.0f;

    float delay = get_cfg_value_f(mat_cfg, CFG_DELAY_BEFORE_EXPOSURE, 0.5f);

    // Elegoo printers use machine-stored motion settings, slicer values are ignored
    // Reference files from Lychee use these specific delay values
    float bottom_delay = 3.0f;
    float normal_delay = 1.0f;

    // Volume and weight
    float bottle_weight_g = get_cfg_value_f(cfg, "bottle_weight") * 1000.0f;
    float bottle_volume_ml = get_cfg_value_f(cfg, "bottle_volume");
    float bottle_cost = get_cfg_value_f(cfg, "bottle_cost");
    float material_density = (bottle_volume_ml > 0) ? (bottle_weight_g / bottle_volume_ml) : 1.1f;

    float volume_mm3 = (stats.objects_used_material + stats.support_used_material);
    float weight_g = (volume_mm3 / 1000.0f) * material_density;
    float price = (bottle_volume_ml > 0) ? ((volume_mm3 / 1000.0f) * bottle_cost / bottle_volume_ml) : 0.0f;

    // Print time estimate
    uint32_t print_time = static_cast<uint32_t>(
        (bottom_layers * bottom_exposure_time) +
        ((layer_count - bottom_layers) * exposure_time) +
        (layer_count * lift_distance / (retract_speed / 60.0f)) +
        (layer_count * lift_distance / (lift_speed / 60.0f)) +
        (layer_count * delay)
    );

    // Calculate header size (fixed fields + previews + delimiters)
    // Fields 0-10: 4+8+32+24+24+32+32+32+2+2+2 = 194 bytes
    // Small preview: 2*116*116 = 26912 bytes
    // Delimiter: 2 bytes
    // Big preview: 2*290*290 = 168200 bytes
    // Delimiter: 2 bytes
    // Fields 15-61: This is complex, let's calculate...
    // Total layers(4) + X res(2) + Y res(2) + mirrors(2) + platform sizes(12) +
    // layer thickness(4) + exposure(4) + delay mode(1) + turn off(4) +
    // bottom times(12) + common times(12) + bottom exposure(4) + bottom layers(4) +
    // lift/retract params(64) + PWM(4) + advance(1) + print time(4) +
    // volume/weight/price(12) + price unit(8) + offset(4) + grayscale(1) + transition(2)
    // = 161 bytes after previews

    size_t header_size = 194 + 26912 + 2 + 168200 + 2 + 161;
    // = 195471 bytes (0x2FB8F)

    try {
        std::ofstream out;
        out.open(fname, std::ios::binary | std::ios::out | std::ios::trunc);

        if (!out.is_open()) {
            throw Slic3r::RuntimeError("Failed to open output file: " + fname);
        }

        // === HEADER INFO ===

        // 0. Version (4 bytes)
        write_string(out, GOO_VERSION, 4);

        // 1. Magic Tag (8 bytes)
        write_bytes(out, GOO_MAGIC_TAG, 8);

        // 2. Software info (32 bytes)
        write_string(out, "PrusaSlicer", 32);

        // 3. Software version (24 bytes)
        write_string(out, SLIC3R_VERSION, 24);

        // 4. File time (24 bytes)
        time_t now = time(nullptr);
        struct tm *t = localtime(&now);
        char time_str[32];
        strftime(time_str, sizeof(time_str), "%Y-%m-%dT%H:%M:%S", t);
        write_string(out, time_str, 24);

        // 5. Printer name (32 bytes)
        write_string(out, "Elegoo Saturn", 32);

        // 6. Printer type (32 bytes)
        write_string(out, "Elegoo Saturn", 32);

        // 7. Profile name (32 bytes)
        write_string(out, "Default", 32);

        // 8. Anti-aliasing level (2 bytes)
        write_u16_be(out, 8);

        // 9. Grey level (2 bytes)
        write_u16_be(out, 1);

        // 10. Blur level (2 bytes)
        write_u16_be(out, 0);

        // 11. Small Preview Image Data (2*116*116 bytes)
        write_bytes(out, small_preview_data.data(), small_preview_data.size());

        // 12. Delimiter
        write_delimiter(out);

        // 13. Big Preview Image Data (2*290*290 bytes)
        write_bytes(out, big_preview_data.data(), big_preview_data.size());

        // 14. Delimiter
        write_delimiter(out);

        // 15. Total layers (4 bytes)
        write_u32_be(out, layer_count);

        // 16. X resolution (2 bytes)
        write_u16_be(out, res_x);

        // 17. Y resolution (2 bytes)
        write_u16_be(out, res_y);

        // 18. X mirror (1 byte)
        write_bool(out, mirror_x);

        // 19. Y mirror (1 byte)
        write_bool(out, mirror_y);

        // 20. X size of platform (4 bytes)
        write_float_be(out, platform_x);

        // 21. Y size of platform (4 bytes)
        write_float_be(out, platform_y);

        // 22. Z size of platform (4 bytes)
        write_float_be(out, platform_z);

        // 23. Layer thickness (4 bytes)
        write_float_be(out, layer_height);

        // 24. Common exposure time (4 bytes)
        write_float_be(out, exposure_time);

        // 25. Exposure delay mode (1 byte) - 1 = use static time
        write_bool(out, true);

        // 26. Turn off time (4 bytes)
        write_float_be(out, 0.0f);

        // 27. Bottom before lift time (4 bytes)
        write_float_be(out, 0.0f);

        // 28. Bottom after lift time (4 bytes)
        write_float_be(out, 0.0f);

        // 29. Bottom after retract time (4 bytes)
        write_float_be(out, bottom_delay);

        // 30. Before lift time (4 bytes)
        write_float_be(out, 0.0f);

        // 31. After lift time (4 bytes)
        write_float_be(out, 0.0f);

        // 32. After retract time (4 bytes)
        write_float_be(out, normal_delay);

        // 33. Bottom exposure time (4 bytes)
        write_float_be(out, bottom_exposure_time);

        // 34. Bottom layers (4 bytes)
        write_u32_be(out, bottom_layers);

        // 35-42. Lift/Retract parameters - Elegoo printers use machine-stored
        // motion settings and ignore slicer values, so write zeros per reference

        // 35. Bottom lift distance (4 bytes)
        write_float_be(out, 0.0f);

        // 36. Bottom lift speed (4 bytes) - mm/min
        write_float_be(out, 0.0f);

        // 37. Lift distance (4 bytes)
        write_float_be(out, 0.0f);

        // 38. Lift speed (4 bytes) - mm/min
        write_float_be(out, 0.0f);

        // 39. Bottom retract distance (4 bytes)
        write_float_be(out, 0.0f);

        // 40. Bottom retract speed (4 bytes) - mm/min
        write_float_be(out, 0.0f);

        // 41. Retract distance (4 bytes)
        write_float_be(out, 0.0f);

        // 42. Retract speed (4 bytes) - mm/min
        write_float_be(out, 0.0f);

        // 43. Bottom second lift distance (4 bytes)
        write_float_be(out, 0.0f);

        // 44. Bottom second lift speed (4 bytes)
        write_float_be(out, 0.0f);

        // 45. Second lift distance (4 bytes)
        write_float_be(out, 0.0f);

        // 46. Second lift speed (4 bytes)
        write_float_be(out, 0.0f);

        // 47. Bottom second retract distance (4 bytes)
        write_float_be(out, 0.0f);

        // 48. Bottom second retract speed (4 bytes)
        write_float_be(out, 0.0f);

        // 49. Second retract distance (4 bytes)
        write_float_be(out, 0.0f);

        // 50. Second retract speed (4 bytes)
        write_float_be(out, 0.0f);

        // 51. Bottom light PWM (2 bytes)
        write_u16_be(out, 255);

        // 52. Light PWM (2 bytes)
        write_u16_be(out, 255);

        // 53. Advance mode (1 byte)
        write_bool(out, false);

        // 54. Printing time (4 bytes)
        write_u32_be(out, print_time);

        // 55. Total volume (4 bytes) - mm³
        write_float_be(out, volume_mm3);

        // 56. Total weight (4 bytes) - g
        write_float_be(out, weight_g);

        // 57. Total price (4 bytes)
        write_float_be(out, price);

        // 58. Price unit (8 bytes)
        write_string(out, "USD", 8);

        // 59. Offset of LayerContent (4 bytes)
        uint32_t layer_content_offset = static_cast<uint32_t>(out.tellp()) + 4 + 1 + 2;
        write_u32_be(out, layer_content_offset);

        // 60. Gray scale level (1 byte) - 1 = 0x00-0xFF range
        write_bool(out, true);

        // 61. Transition layers (2 bytes)
        uint16_t transition_layers = static_cast<uint16_t>(bottom_layers * 2);
        write_u16_be(out, transition_layers);

        // === LAYER CONTENT ===
        float z_position = 0.0f;
        for (size_t i = 0; i < layer_count; i++) {
            const sla::EncodedRaster &rst = m_layers[i];

            // Calculate Z position
            if (i == 0) {
                z_position = initial_layer_height;
            } else if (i < bottom_layers) {
                z_position += initial_layer_height;
            } else {
                z_position += layer_height;
            }

            bool is_bottom = (i < bottom_layers);

            // Layer definition (fields 1-18)

            // 1. Pause flag (2 bytes)
            write_u16_be(out, 0);

            // 2. Pause position Z (4 bytes)
            write_float_be(out, 0.0f);

            // 3. Layer position Z (4 bytes)
            write_float_be(out, z_position);

            // 4. Layer exposure time (4 bytes)
            write_float_be(out, is_bottom ? bottom_exposure_time : exposure_time);

            // 5. Layer off time (4 bytes)
            write_float_be(out, 0.0f);

            // 6. Before lift time (4 bytes)
            write_float_be(out, 0.0f);

            // 7. After lift time (4 bytes)
            write_float_be(out, 0.0f);

            // 8. After retract time (4 bytes)
            write_float_be(out, is_bottom ? bottom_delay : normal_delay);

            // 9. Lift distance (4 bytes)
            write_float_be(out, is_bottom ? bottom_lift_distance : lift_distance);

            // 10. Lift speed (4 bytes) - mm/min
            write_float_be(out, is_bottom ? bottom_lift_speed : lift_speed);

            // 11. Second lift distance (4 bytes)
            write_float_be(out, 0.0f);

            // 12. Second lift speed (4 bytes)
            write_float_be(out, 0.0f);

            // 13. Retract distance (4 bytes)
            write_float_be(out, is_bottom ? bottom_lift_distance : lift_distance);

            // 14. Retract speed (4 bytes) - mm/min
            write_float_be(out, is_bottom ? bottom_retract_speed : retract_speed);

            // 15. Second retract distance (4 bytes)
            write_float_be(out, 0.0f);

            // 16. Second retract speed (4 bytes)
            write_float_be(out, 0.0f);

            // 17. Light PWM (2 bytes)
            write_u16_be(out, 255);

            // 18. Delimiter
            write_delimiter(out);

            // Data size (4 bytes) - size of image data including magic and checksum
            const uint8_t *rle_data = reinterpret_cast<const uint8_t*>(rst.data());
            size_t rle_size = rst.size();
            uint32_t data_size = static_cast<uint32_t>(rle_size + 2);  // +1 magic, +1 checksum
            write_u32_be(out, data_size);

            // Image data: magic + RLE data + checksum
            write_u8(out, GOO_RLE_MAGIC);
            write_bytes(out, rle_data, rle_size);
            uint8_t checksum = calc_checksum(rle_data, rle_size);
            write_u8(out, checksum);

            // Delimiter
            write_delimiter(out);
        }

        // === ENDING STRING ===
        write_bytes(out, GOO_ENDING, 11);

        out.close();

    } catch (std::exception& e) {
        BOOST_LOG_TRIVIAL(error) << "GOO export error: " << e.what();
        throw;
    }
}

// Factory function for registry
ArchiveEntry goo_sla_format()
{
    ArchiveEntry entry("goo");

    entry.desc = L("GOO archive (Elegoo)");
    entry.ext = "goo";
    entry.wrfactoryfn = [](const auto &cfg) {
        return std::make_unique<GOOArchive>(cfg);
    };

    return entry;
}

} // namespace Slic3r
