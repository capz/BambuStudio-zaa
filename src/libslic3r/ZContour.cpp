#include "ZContour.hpp"
#include "ExtrusionEntityCollection.hpp"
#include "Layer.hpp"
#include "Print.hpp"

namespace Slic3r {

double ZContour::model_z(const Layer& layer)
{
    return layer.print_z - layer.object()->slicing_parameters().object_print_z_min;
}

double ZContour::offset(const Point& point, double z, double height, ExtrusionRole role) const
{
    // Start just above the allowed band. A downward ray must enter an upward-facing
    // surface within this layer before any displacement is permitted.
    const double upper = plane_offset(height);
    const Vec3d from(unscale<double>(point.x()), unscale<double>(point.y()), z + upper + EPSILON);
    const auto hit = index.query_ray_hit(from, -Vec3d::UnitZ());
    if (!hit.is_hit() || hit.normal().z() <= EPSILON)
        return 0.;
    const double dz = upper + EPSILON - hit.distance();
    if (dz < upper - height || dz > upper || (role == erExternalPerimeter && dz > 0.))
        return 0.;
    // Match the resolution of XYZ coordinates in the G-code formatter.
    return std::round(dz * 1000.) / 1000.;
}

std::vector<ZContour::Sample> ZContour::sample(const ExtrusionPath& path, double z, double height) const
{
    const ExtrusionRole role = path.role();
    const auto& points = path.polyline.points;
    if ((role != erTopSolidInfill && role != erIroning && role != erPerimeter && role != erExternalPerimeter) ||
        path.is_force_no_extrusion() || points.size() < 2 || path.height <= 0. || height <= 0. ||
        dynamic_cast<const ExtrusionPathSloped*>(&path))
        return {};

    std::vector<Sample> samples;
    samples.push_back({points.front(), offset(points.front(), z, height, role)});
    bool changed = samples.front().dz != 0.;
    for (size_t j = 1; j < points.size(); ++j) {
        const Point& a = points[j - 1];
        const Point& b = points[j];
        const Vec2d delta = (b - a).cast<double>();
        const int steps = static_cast<int>(std::ceil(unscale<double>(delta.norm()) / 0.1));
        const size_t start = samples.size() - 1;
        for (int i = 1; i <= steps; ++i) {
            const Point xy = i == steps ? b : Point((a.cast<double>() + delta * (double(i) / steps)).array().round().cast<coord_t>().matrix());
            const double dz = offset(xy, z, height, role);
            changed |= dz != 0.;
            // Collapse flat runs within this XY edge, keeping all corners and slope transitions.
            if (samples.size() > start + 1 && samples.back().dz == dz && samples[samples.size()-2].dz == dz)
                samples.back().xy = xy;
            else
                samples.push_back({xy, dz});
        }
    }
    if (!changed)
        samples.clear();
    return samples;
}

bool ZContour::affects(const Layer& layer) const
{
    if (!layer.lower_layer)
        return false;
    const auto adjusted = [&](const ExtrusionPath& path) {
        return !sample(path, model_z(layer), layer.height).empty();
    };
    const auto any_path = [&](const auto& visit, const ExtrusionEntity& entity) -> bool {
        if (const auto* collection = dynamic_cast<const ExtrusionEntityCollection*>(&entity))
            return std::any_of(collection->entities.begin(), collection->entities.end(),
                [&](const ExtrusionEntity* child) { return visit(visit, *child); });
        if (const auto* path = dynamic_cast<const ExtrusionPath*>(&entity))
            return adjusted(*path);
        if (const auto* loop = dynamic_cast<const ExtrusionLoop*>(&entity))
            return std::any_of(loop->paths.begin(), loop->paths.end(), adjusted);
        if (const auto* multi = dynamic_cast<const ExtrusionMultiPath*>(&entity))
            return std::any_of(multi->paths.begin(), multi->paths.end(), adjusted);
        return false;
    };
    for (const LayerRegion* region : layer.regions())
        if (any_path(any_path, region->fills) || any_path(any_path, region->perimeters))
            return true;
    return false;
}

}
