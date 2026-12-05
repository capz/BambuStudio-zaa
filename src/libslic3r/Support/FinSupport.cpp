#include "FinSupport.hpp"

#include "ClipperUtils.hpp"
#include "Flow.hpp"
#include "Layer.hpp"
#include "Print.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace Slic3r {
namespace {

// Geometry reference (MIT): https://github.com/gittrahan/support-fins/tree/a47cf47
// Seated thin walls, a widened foot and one-layer tines at reachable edges.
constexpr double fin_pitch = 4.;
constexpr double wall_clearance = 0.2;
constexpr double foot_height = 0.8;
constexpr double tine_pitch = 3.;

struct WallLayer {
    Polylines paths;
    Polygons footprint;
    size_t body_path_count = 0;
};

struct AcceptedLayer {
    ExtrusionEntityCollection fills;
    Polygons footprint;
};

struct FinWall {
    std::vector<WallLayer> layers;
    Polygons coverage;
};

void check_cancellation(const PrintObject &object)
{
    if (object.print()->canceled())
        throw CanceledException();
}

Point displaced(const Point &point, const Vec2d &direction, double distance)
{
    return (point.cast<double>() + direction * distance).array().round().cast<coord_t>().matrix();
}

Polygons stroke(const Polyline &line, double radius)
{
    // Keep round ends accurate at print scale without sub-micron vertices.
    const double arc_tolerance = std::min(scale_(0.005), 0.02 * radius);
    return offset(line, float(radius), ClipperLib::jtRound, arc_tolerance, ClipperLib::etOpenRound);
}

void append_stroke(Polygons &polygons, const Polyline &line, double radius)
{
    polygons_append(polygons, stroke(line, radius));
}

std::optional<size_t> fin_support_extruder(const PrintObject &object)
{
    const Print &print = *object.print();
    const auto &config = print.config();
    const size_t extruder_count = config.nozzle_diameter.size();
    if (extruder_count == 1)
        return 0;

    // Automatic mapping is resolved after support generation.
    const FilamentMapMode mode = print.get_filament_map_mode();
    const int filament = object.config().support_filament.value;
    if (filament > 0 && size_t(filament) <= config.filament_map.size() &&
        (mode == fmmManual || mode == fmmNozzleManual)) {
        const size_t extruder = print.get_extruder_id(filament - 1);
        if (extruder < extruder_count)
            return extruder;
    }
    return std::nullopt;
}

double neighbor_margin(const PrintObject &neighbor)
{
    const auto &config = neighbor.config();
    const BrimType brim_type = config.brim_type.value;
    const double brim = brim_type == btNoBrim || brim_type == btInnerOnly ? 0. :
        std::max(0., config.brim_width.value) + std::max(0., config.brim_object_gap.value);
    const double raft = neighbor.has_raft() ? std::max(0., config.raft_expansion.value) : 0.;
    const double base = neighbor.has_raft() || (neighbor.has_support() && config.support_type.value != stFinsAuto) ?
        std::max(0., config.raft_first_layer_expansion.value) : 0.;
    return std::max(fin_pitch, brim + raft + base + wall_clearance);
}

// Each copy shares toolpaths, so a wall must fit under every instance's
// transform. Leave breathing room around neighboring objects and their fins.
ExPolygons available_bed(const PrintObject &object, std::optional<size_t> extruder)
{
    const Print &print = *object.print();
    const PrintConfig &config = print.config();
    Polygons bed{Polygon::new_scale(config.printable_area.values)};
    const auto &reach = config.extruder_printable_area.values;
    const bool known_reach = extruder && *extruder < reach.size();
    for (size_t i = 0; i < reach.size(); ++i) {
        const auto &area = reach[i];
        if ((!known_reach || i == *extruder) && area.size() >= 3)
            bed = intersection(bed, Polygons{Polygon::new_scale(area)});
    }

    const auto &excluded = config.bed_exclude_area.values;
    for (size_t i = 0; i + 3 < excluded.size(); i += 4) {
        Polygon keepout = Polygon::new_scale({excluded[i], excluded[i + 1], excluded[i + 2], excluded[i + 3]});
        keepout.make_counter_clockwise();
        bed = diff(bed, Polygons{std::move(keepout)});
    }

    ExPolygons common;
    bool first = true;
    for (const PrintInstance &instance : object.instances()) {
        const Point shift = instance.shift_without_plate_offset();
        Polygons local_bed = bed;
        for (Polygon &poly : local_bed)
            poly.translate(-shift);
        Polygons neighbors;
        for (const PrintObject *other : print.objects()) {
            const coord_t clearance = scale_(neighbor_margin(*other));
            const Point margin(clearance, clearance);
            for (const PrintInstance &neighbor : other->instances()) {
                if (&neighbor == &instance)
                    continue;
                const Point delta = neighbor.shift_without_plate_offset() - shift;
                const BoundingBox bbox = other->bounding_box();
                BoundingBox padded(bbox.min + delta - margin, bbox.max + delta + margin);
                neighbors.push_back(padded.polygon());
            }
        }
        ExPolygons local = diff_ex(local_bed, union_(neighbors));
        common = first ? std::move(local) : intersection_ex(common, local);
        first = false;
    }
    return common;
}

double layer_clearance(const PrintObjectConfig &config, bool first_layer)
{
    const double requested = first_layer ? config.support_object_first_layer_gap.value :
                                           config.support_object_xy_distance.value;
    return scale_(std::max(wall_clearance, requested));
}

Flow fin_layer_flow(const PrintObject &object, const Layer &layer, bool first_layer, std::optional<size_t> extruder)
{
    if (!extruder)
        return first_layer ? support_material_1st_layer_flow(&object, float(layer.height)) :
                             support_material_flow(&object, float(layer.height));

    const PrintConfig &print_config = object.print()->config();
    const auto &support_width = first_layer && print_config.initial_layer_line_width.value > 0 ?
        print_config.initial_layer_line_width : object.config().support_line_width;
    return Flow::new_from_config_width(frSupportMaterial, support_width.value > 0 ? support_width : object.config().line_width,
        float(print_config.nozzle_diameter.get_at(*extruder)), float(layer.height));
}

Polylines wall_paths(const Line &run, const Vec2d &normal, const Flow &flow, const Layer &layer, bool tip)
{
    if (tip)
        return {Polyline(run.a, run.b)};

    const bool foot = layer.print_z <= foot_height + EPSILON || layer.id() == 0;
    const double spacing = scale_(flow.spacing());
    Polylines paths;
    if (foot)
        paths.emplace_back(run.a, run.b);
    const double lateral = foot ? spacing : 0.5 * spacing;
    const double inset = foot ? std::min(0.2, spacing / run.length()) : 0.;
    const Point start = lerp(run.a, run.b, inset);
    const Point end = lerp(run.b, run.a, inset);
    for (double side : {-1., 1.})
        paths.emplace_back(displaced(start, normal, side * lateral), displaced(end, normal, side * lateral));
    return paths;
}

// Find the first side surface in reach of the bead. The centerline stays
// outside the part, with only the round end of the bead touching the surface.
void add_tines(WallLayer &wall, const Vec2d &normal, double width, double spacing,
    const Layer &layer, const Polygons &blockers, const ExPolygons &bed, const Polygons &occupied)
{
    const auto add_side = [&](Point a, Point b, const Vec2d &outward) {
        const double length = (b - a).cast<double>().norm();
        for (double pos = 0.5 * scale_(tine_pitch); pos < length; pos += scale_(tine_pitch)) {
            const Point edge = lerp(a, b, pos / length);
            const auto contacts = intersection_pl(
                Polyline(edge, displaced(edge, outward, scale_(wall_clearance) + 2. * width)), layer.lslices);
            double distance = scale_(wall_clearance) + 2. * width;
            for (const Polyline &contact : contacts)
                for (const Point &point : contact.points)
                    distance = std::min(distance, (point - edge).cast<double>().dot(outward));
            if (contacts.empty() || distance <= 0.5 * width)
                continue;

            const Point root = displaced(edge, outward, 0.35 * width);
            const Point tip = displaced(edge, outward, distance - 0.45 * width);
            if ((tip - root).cast<double>().dot(outward) < 0.35 * spacing)
                continue;
            Polyline tine(root, tip);
            Polygons footprint = stroke(tine, 0.5 * width);
            if (!diff(footprint, bed).empty() || overlaps(footprint, blockers) || overlaps(footprint, occupied) ||
                area(intersection(layer.lslices, footprint)) > 0.18 * width * width)
                continue;
            wall.paths.push_back(std::move(tine));
            polygons_append(wall.footprint, std::move(footprint));
        }
    };
    const Line left(wall.paths[wall.paths.size() - 2].front(), wall.paths[wall.paths.size() - 2].back());
    const Line right(wall.paths.back().front(), wall.paths.back().back());
    add_side(left.a, left.b, -normal);
    add_side(right.a, right.b, normal);
}

FinWall build_wall(const PrintObject &object, const Line &run, size_t top, const std::vector<Flow> &flows,
    const ExPolygons &bed, const FinSupportRegions &regions, const std::vector<AcceptedLayer> &accepted,
    const std::vector<FinWall> &in_region)
{
    const Vec2d heading = (run.b - run.a).cast<double>().normalized();
    const Vec2d normal(-heading.y(), heading.x());
    const Polygons no_blockers;
    FinWall wall;
    wall.layers.reserve(top + 1);
    double next_tine_z = foot_height;
    for (size_t i = 0; i <= top; ++i) {
        if (i % 32 == 0)
            check_cancellation(object);
        const Layer &layer = *object.layers()[i];
        const Flow &flow = flows[i];
        const double width = flow.scaled_width();
        const double clearance = layer_clearance(object.config(), i == 0);
        const bool tip = i == top && i > 0;
        WallLayer plan;
        plan.paths = wall_paths(run, normal, flow, layer, tip);
        plan.body_path_count = plan.paths.size();
        Polygons occupied = accepted[i].footprint;
        for (const FinWall &neighbor : in_region)
            if (i < neighbor.layers.size())
                polygons_append(occupied, neighbor.layers[i].footprint);
        const Polygons &blockers = i < regions.blockers.size() ? regions.blockers[i] : no_blockers;

        Polygons clearance_shape;
        for (const Polyline &line : plan.paths) {
            append_stroke(plan.footprint, line, 0.5 * width);
            append_stroke(clearance_shape, line, 0.5 * width + clearance);
        }
        plan.footprint = union_(plan.footprint);
        if (!intersection(layer.lslices, union_(clearance_shape)).empty() ||
            !diff(plan.footprint, bed).empty() || overlaps(plan.footprint, occupied) ||
            overlaps(plan.footprint, blockers))
            return {};

        if (i > 0 && !tip && layer.print_z + EPSILON >= next_tine_z) {
            add_tines(plan, normal, width, scale_(flow.spacing()), layer, blockers, bed, occupied);
            next_tine_z = layer.print_z + tine_pitch;
        }
        wall.layers.push_back(std::move(plan));
    }
    wall.coverage = stroke(Polyline(run.a, run.b), scale_(0.5 * fin_pitch) + flows[top].scaled_width());
    return wall;
}

bool sufficiently_covered(const ExPolygon &region, const Polygons &covered, double bead_width)
{
    // Do not reject a wall for the sub-bead slivers left by rounded ends.
    const ExPolygons missed = diff_ex(region, union_ex(covered));
    return area(missed) <= 0.1 * region.area() && offset_ex(missed, -0.5 * bead_width).empty();
}

void append_wall(AcceptedLayer &accepted, WallLayer &&wall, const Flow &flow)
{
    polygons_append(accepted.footprint, std::move(wall.footprint));
    const bool has_tines = wall.body_path_count < wall.paths.size();
    ExtrusionEntityCollection ordered_wall;
    ordered_wall.no_sort = true;
    ExtrusionEntityCollection &fills = has_tines ? ordered_wall : accepted.fills;
    for (size_t i = 0; i < wall.paths.size(); ++i) {
        if (i < wall.body_path_count) {
            ExtrusionPath path(erSupportMaterial, flow.mm3_per_mm(), flow.width(), flow.height());
            path.polyline = std::move(wall.paths[i]);
            fills.append(std::move(path));
        } else {
            ExtrusionPathOriented tine(erSupportMaterial, flow.mm3_per_mm(), flow.width(), flow.height());
            tine.polyline = std::move(wall.paths[i]);
            fills.append(std::move(tine));
        }
    }
    // Lay the wall before its tines, then print the tines root to tip.
    if (has_tines)
        accepted.fills.append(std::move(ordered_wall));
}

} // namespace

bool generate_fin_support_walls(PrintObject &object, const FinSupportRegions &regions)
{
    if (std::all_of(regions.overhangs.begin(), regions.overhangs.end(), [](const Polygons &p) { return p.empty(); }))
        return true;
    const auto layers = object.layers();
    // This generator seats the walls on the build plate, so it needs an
    // object layer grid starting at the bed.
    if (layers.empty() || layers.front()->bottom_z() > EPSILON)
        return false;
    const auto extruder = fin_support_extruder(object);
    const ExPolygons bed = available_bed(object, extruder);
    if (bed.empty())
        return false;

    std::vector<Flow> flows;
    flows.reserve(layers.size());
    for (size_t i = 0; i < layers.size(); ++i)
        flows.push_back(fin_layer_flow(object, *layers[i], i == 0, extruder));
    std::vector<AcceptedLayer> accepted(layers.size());
    std::vector<Polygons> coverage_by_layer(layers.size());
    size_t projected_layers = 0;
    Polygons lower_keepout;
    double seat_margin = 0.;
    const double z_gap = std::max(0., object.config().support_top_z_distance.value);
    const auto &print_config = object.print()->config();
    const auto &height_limits = print_config.extruder_printable_height.values;
    double height_limit = print_config.printable_height.value;
    const bool known_limit = extruder && *extruder < height_limits.size();
    for (size_t i = 0; i < height_limits.size(); ++i)
        if ((!known_limit || i == *extruder) && height_limits[i] > 0.)
            height_limit = std::min(height_limit, height_limits[i]);

    for (size_t i = 1; i < regions.overhangs.size(); ++i) {
        check_cancellation(object);
        if (regions.overhangs[i].empty())
            continue;
        const double contact_z = layers[i]->bottom_z();
        const double top_limit = contact_z - z_gap;
        size_t end = i;
        while (end > 0 && layers[end - 1]->print_z > top_limit + EPSILON)
            --end;
        if (end == 0 || layers[end - 1]->print_z > height_limit ||
            contact_z - layers[end - 1]->print_z > z_gap + layers[end]->height + EPSILON)
            return false;
        const size_t top = end - 1;

        for (; projected_layers < end; ++projected_layers) {
            const size_t z = projected_layers;
            const double wall_radius = flows[z].scaled_width() * 0.5 + scale_(flows[z].spacing()) +
                layer_clearance(object.config(), z == 0) + scale_(0.02);
            seat_margin = std::max(seat_margin, wall_radius);
            polygons_append(lower_keepout, offset(layers[z]->lslices, wall_radius));
            lower_keepout = union_(lower_keepout);
        }

        for (const ExPolygon &region : union_ex(regions.overhangs[i])) {
            const double width = flows[top].scaled_width();
            Polygons &covered = coverage_by_layer[top];
            if (sufficiently_covered(region, covered, width))
                continue;
            const ExPolygons remaining = diff_ex(region, union_ex(covered));
            const Lines edges = region.contour.lines();
            const auto longest = std::max_element(edges.begin(), edges.end(), [](const Line &a, const Line &b) {
                return a.length() < b.length();
            });
            if (longest == edges.end())
                return false;
            const Vec2d direction = (longest->b - longest->a).cast<double>();
            const double heading = std::atan2(direction.y(), direction.x());

            std::vector<FinWall> walls;
            Polygons trial_coverage;
            bool fits = false;
            for (int attempt = 0; attempt < 4; ++attempt) {
                const double angle = attempt < 2 ? heading : heading + PI * 0.5;
                walls.clear();
                trial_coverage = covered;
                ExPolygons rotated = remaining;
                for (ExPolygon &patch : rotated)
                    patch.rotate(-angle);
                const BoundingBox bounds = get_extents(rotated);
                const double span = double(bounds.size().y());
                const double pitch = scale_(fin_pitch);
                // Try a row just beyond the foot clearance so its tines can
                // reach the overhang's side. Fall back to the centered grid.
                const double inset = std::min(0.5 * span, seat_margin + scale_(0.06));
                const bool edge_rows = attempt % 2 == 0 && span > 2. * inset;
                const int rows = edge_rows ? 1 + int(std::ceil((span - 2. * inset) / pitch)) :
                                             std::max(1, int(std::ceil(span / pitch)));
                for (int row = 0; row < rows; ++row) {
                    check_cancellation(object);
                    const double offset = edge_rows ? inset + row * (span - 2. * inset) / (rows - 1) :
                                                      (row + 0.5) * span / rows;
                    const coord_t y = bounds.min.y() + coord_t(offset);
                    const Polyline scan(Point(bounds.min.x() - 1, y), Point(bounds.max.x() + 1, y));
                    for (Polyline segment : intersection_pl(scan, rotated)) {
                        segment.rotate(angle);
                        for (const Polyline &clear : diff_pl(segment, lower_keepout)) {
                            if (clear.length() < std::max(scale_(1.2), 3. * width))
                                continue;
                            FinWall wall = build_wall(object, Line(clear.front(), clear.back()), top, flows,
                                                      bed, regions, accepted, walls);
                            if (wall.layers.empty())
                                continue;
                            polygons_append(trial_coverage, wall.coverage);
                            walls.push_back(std::move(wall));
                        }
                    }
                }
                if ((fits = sufficiently_covered(region, trial_coverage, width)))
                    break;
            }
            if (!fits)
                return false;

            covered = union_(trial_coverage);
            for (FinWall &wall : walls)
                for (size_t z = 0; z < wall.layers.size(); ++z)
                    append_wall(accepted[z], std::move(wall.layers[z]), flows[z]);
        }
    }

    check_cancellation(object);
    int support_layer_id = 0;
    for (size_t i = 0; i < accepted.size(); ++i) {
        if (accepted[i].fills.empty())
            continue;
        SupportLayer *support = object.add_support_layer(support_layer_id++, 0, layers[i]->height, layers[i]->print_z);
        support->support_islands = union_ex(accepted[i].footprint);
        support->support_fills = std::move(accepted[i].fills);
    }
    return true;
}

} // namespace Slic3r
