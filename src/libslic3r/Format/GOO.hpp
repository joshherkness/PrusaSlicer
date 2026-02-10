///|/ Copyright (c) Prusa Research 2024
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef _SLIC3R_FORMAT_GOO_HPP_
#define _SLIC3R_FORMAT_GOO_HPP_

#include <stdint.h>
#include <string>
#include <memory>
#include <utility>

#include "SLAArchiveWriter.hpp"
#include "SLAArchiveFormatRegistry.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/GCode/ThumbnailData.hpp"
#include "libslic3r/SLA/RasterBase.hpp"

namespace Slic3r {
class SLAPrint;
}  // namespace Slic3r

namespace Slic3r {

class GOOArchive: public SLAArchiveWriter {
    SLAPrinterConfig m_cfg;

protected:
    std::unique_ptr<sla::RasterBase> create_raster() const override;
    sla::RasterEncoder get_encoder() const override;

    SLAPrinterConfig & cfg() { return m_cfg; }
    const SLAPrinterConfig & cfg() const { return m_cfg; }

public:

    GOOArchive() = default;
    explicit GOOArchive(const SLAPrinterConfig &cfg): m_cfg(cfg) {}
    explicit GOOArchive(SLAPrinterConfig &&cfg): m_cfg(std::move(cfg)) {}

    void export_print(const std::string     fname,
                      const SLAPrint       &print,
                      const ThumbnailsList &thumbnails,
                      const std::string    &projectname = "") override;
};

// Factory function for registry integration
ArchiveEntry goo_sla_format();

} // namespace Slic3r

#endif // _SLIC3R_FORMAT_GOO_HPP_
