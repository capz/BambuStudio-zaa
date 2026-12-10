#ifndef slic3r_FinSupport_hpp_
#define slic3r_FinSupport_hpp_

#include "libslic3r/Polygon.hpp"

namespace Slic3r {

class PrintObject;

struct FinSupportRegions {
    std::vector<Polygons> overhangs;
    std::vector<Polygons> blockers;
    std::vector<Polygons> enforcers;
};

// Install fin paths only after all meaningful overhangs have support.
bool generate_fin_support_walls(PrintObject &object, const FinSupportRegions &regions);

} // namespace Slic3r

#endif
