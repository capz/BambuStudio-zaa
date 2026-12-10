#ifndef slic3r_ZContour_hpp_
#define slic3r_ZContour_hpp_

#include "ExtrusionEntity.hpp"
#include "SLA/IndexedMesh.hpp"
#include "TriangleMesh.hpp"

namespace Slic3r {
class Layer;

// Mesh and index share a lifetime: IndexedMesh holds a reference to the triangle set.
class ZContour {
public:
    explicit ZContour(TriangleMesh source) : mesh(std::move(source)), index(mesh) {}
    ZContour(const ZContour&) = delete;
    ZContour& operator=(const ZContour&) = delete;

    struct Sample { Point xy; double dz; };
    // Empty for planar paths. Coordinates are centered object coordinates.
    std::vector<Sample> sample(const ExtrusionPath& path, double model_z, double layer_height) const;
    bool affects(const Layer& layer) const;
    static double model_z(const Layer& layer);
    static double plane_offset(double height) { return std::min(0.05, height * 0.5); }

private:
    TriangleMesh mesh;
    sla::IndexedMesh index;
    double offset(const Point& point, double z, double height, ExtrusionRole role) const;
};
}

#endif
