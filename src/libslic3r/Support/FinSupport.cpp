#include "FinSupport.hpp"

#include "ClipperUtils.hpp"
#include "Flow.hpp"
#include "Layer.hpp"
#include "Print.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

namespace Slic3r {
namespace {

// Geometry reference (MIT): https://github.com/gittrahan/support-fins/tree/a47cf47
// Seated thin walls, a widened foot and one-layer tines at reachable edges.
constexpr double fin_pitch = 4.;
constexpr double wall_clearance = 0.2;
constexpr double foot_height = 0.8;
constexpr double tine_pitch = 3.;

// Gridfins Sway braces use different faces and clearances from the overhang walls.
constexpr double sway_min_face_height = 30.;
constexpr double sway_top_gap = 1.;
constexpr double sway_clearance = 1.;
constexpr double sway_foot_height = 0.6;
constexpr double sway_foot_margin = 3.;
constexpr double sway_max_lean = 0.5773502692; // Tangent of 30 degrees.
constexpr double sway_face_alignment = 0.8660254038; // Cosine of 30 degrees.
constexpr double sway_max_tine_span = 1.5;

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

struct TineMaterial {
    std::vector<Flow> interface_flows;
    ExPolygons interface_bed;
    double interface_height = 0.;

    bool uses_interface() const { return !interface_flows.empty(); }
    bool printable_at(double print_z) const { return !uses_interface() || print_z <= interface_height + EPSILON; }
    const Flow &flow(size_t i, const Flow &base_flow) const { return uses_interface() ? interface_flows[i] : base_flow; }
    const ExPolygons &bed(const ExPolygons &base_bed) const { return uses_interface() ? interface_bed : base_bed; }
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

std::optional<size_t> fin_support_extruder(const PrintObject &object, int filament)
{
    const Print &print = *object.print();
    const auto &config = print.config();
    const size_t extruder_count = config.nozzle_diameter.size();
    if (extruder_count == 1)
        return 0;

    // Automatic mapping is resolved after support generation.
    const FilamentMapMode mode = print.get_filament_map_mode();
    if (filament > 0 && size_t(filament) <= config.filament_map.size() &&
        (mode == fmmManual || mode == fmmNozzleManual)) {
        const size_t extruder = print.get_extruder_id(filament - 1);
        if (extruder < extruder_count)
            return extruder;
    }
    return std::nullopt;
}

double fin_printable_height(const PrintConfig &config, std::optional<size_t> extruder)
{
    double height = config.printable_height.value;
    const auto &limits = config.extruder_printable_height.values;
    const bool known_limit = extruder && *extruder < limits.size();
    for (size_t i = 0; i < limits.size(); ++i)
        if ((!known_limit || i == *extruder) && limits[i] > 0.)
            height = std::min(height, limits[i]);
    return height;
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

bool uses_sway_braces(const PrintObject &object)
{
    return object.config().support_sway_braces.value && object.config().support_type.value == stFinsAuto &&
        object.config().enable_support.value && !object.has_raft() && object.height() >= scale_(sway_min_face_height);
}

Polygons limit_sway_bed(const Polygons &bed, const Point &neighbor)
{
    if (bed.empty() || neighbor == Point(0, 0))
        return {};

    // Print objects can generate supports concurrently. Leave air at a shared
    // dividing line so two neighboring copies cannot place intersecting ribs.
    const Vec2d outward = neighbor.cast<double>().normalized();
    const Vec2d across(-outward.y(), outward.x());
    const Point center = displaced(lerp(Point(0, 0), neighbor, 0.5), outward, -scale_(0.5 * sway_clearance));
    const BoundingBox bounds = get_extents(bed);
    const double extent = bounds.size().cast<double>().norm() + (bounds.center() - center).cast<double>().norm() + 1.;
    const Point left = displaced(center, across, extent);
    const Point right = displaced(center, across, -extent);
    Polygon partition({left, right, displaced(right, outward, -extent), displaced(left, outward, -extent)});
    partition.make_counter_clockwise();
    return intersection(bed, Polygons{std::move(partition)});
}

// Each copy shares toolpaths, so a wall must fit under every instance's
// transform. Leave breathing room around neighboring objects and their fins.
ExPolygons available_bed(const PrintObject &object, std::optional<size_t> extruder, bool for_sway_braces = false)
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
                if (for_sway_braces && uses_sway_braces(*other))
                    local_bed = limit_sway_bed(local_bed, delta);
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

Flow fin_layer_flow(const PrintObject &object, const Layer &layer, bool first_layer,
                   std::optional<size_t> extruder, FlowRole role)
{
    const auto &full_config = object.print()->full_print_config();
    // In multi-diameter mode the filament selection determines the active nozzle,
    // even when several nozzles share one physical extruder.
    if (!extruder || multi_nozzle_diameter_mode_enabled(full_config)) {
        if (role == frSupportMaterialInterface)
            return support_material_interface_flow(&object, float(layer.height));
        return first_layer ? support_material_1st_layer_flow(&object, float(layer.height)) :
                             support_material_flow(&object, float(layer.height));
    }

    const PrintConfig &print_config = object.print()->config();
    const auto &support_width = first_layer && print_config.initial_layer_line_width.value > 0 ?
        print_config.initial_layer_line_width : object.config().support_line_width;
    return Flow::new_from_config_width(role, support_width.value > 0 ? support_width : object.config().line_width,
        float(primary_nozzle_diameter(full_config)), float(print_config.nozzle_diameter.get_at(*extruder)),
        float(layer.height), false);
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

bool add_tine(WallLayer &wall, Polyline tine, double width, const Layer &layer, const ExPolygons &bed,
              const Polygons &blockers, const Polygons &occupied, const Polygons *previous_support)
{
    // A separate interface tool may print first on this layer. Anchor its
    // starting point to support already printed on the layer below.
    if (previous_support && !contains(*previous_support, tine.front()))
        return false;
    Polygons footprint = stroke(tine, 0.5 * width);
    if (!diff(footprint, bed).empty() || overlaps(footprint, blockers) || overlaps(footprint, occupied) ||
        area(intersection(layer.lslices, footprint)) > 0.18 * width * width)
        return false;
    wall.paths.push_back(std::move(tine));
    polygons_append(wall.footprint, std::move(footprint));
    return true;
}

// The centerline stays outside the part and the round end touches the surface.
void add_tines(WallLayer &wall, const Vec2d &normal, double body_width, const Flow &tine_flow,
    const Layer &layer, const Polygons &blockers, const ExPolygons &bed, const Polygons &occupied, const Polygons *previous_support)
{
    const double width = tine_flow.scaled_width();
    const double min_length = 0.35 * scale_(tine_flow.spacing());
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

            const Point root = displaced(edge, outward, 0.35 * body_width);
            const Point tip = displaced(edge, outward, distance - 0.45 * width);
            if ((tip - root).cast<double>().dot(outward) < min_length)
                continue;
            add_tine(wall, Polyline(root, tip), width, layer, bed, blockers, occupied, previous_support);
        }
    };
    const Line left(wall.paths[wall.paths.size() - 2].front(), wall.paths[wall.paths.size() - 2].back());
    const Line right(wall.paths.back().front(), wall.paths.back().back());
    add_side(left.a, left.b, -normal);
    add_side(right.a, right.b, normal);
}

FinWall build_wall(const PrintObject &object, const Line &run, size_t top, const std::vector<Flow> &flows,
    const ExPolygons &bed, const FinSupportRegions &regions, const std::vector<AcceptedLayer> &accepted,
    const std::vector<FinWall> &in_region, const TineMaterial &tines)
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

        if (i > 0 && !tip && layer.print_z + EPSILON >= next_tine_z && tines.printable_at(layer.print_z)) {
            const Polygons *previous_support = tines.uses_interface() ? &wall.layers.back().footprint : nullptr;
            add_tines(plan, normal, width, tines.flow(i, flow), layer, blockers, tines.bed(bed), occupied, previous_support);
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

Polygons bead_supported_area(const Layer &layer, const Layer &below)
{
    if (layer.regions().empty() || below.regions().empty())
        return {};

    float width = std::numeric_limits<float>::max();
    for (const Layer *current : {&layer, &below})
        for (const LayerRegion *region : current->regions())
            width = std::min(width, float(region->flow(frExternalPerimeter).scaled_width()));

    // Use the automatic overhang detector's half-bead allowance. Only apply
    // it to islands with at least a bead of solid overlap on the layer below.
    const float half_width = 0.5f * width;
    const Polygons beneath = offset(below.lslices, half_width);
    Polygons supported;
    for (const ExPolygon &island : layer.lslices) {
        const ExPolygons overlap = intersection_ex(ExPolygons{island}, below.lslices);
        if (!offset_ex(overlap, -half_width).empty())
            polygons_append(supported, intersection(beneath, island));
    }
    return supported;
}

void append_wall(AcceptedLayer &accepted, WallLayer &&wall, const Flow &flow, const TineMaterial &tines, size_t layer)
{
    polygons_append(accepted.footprint, std::move(wall.footprint));
    const bool ordered = wall.body_path_count < wall.paths.size() && !tines.uses_interface();
    ExtrusionEntityCollection ordered_wall;
    ordered_wall.no_sort = true;
    ExtrusionEntityCollection &fills = ordered ? ordered_wall : accepted.fills;
    const auto tine_role = tines.uses_interface() ? erSupportMaterialInterface : erSupportMaterial;
    const auto &tine_flow = tines.flow(layer, flow);
    for (size_t i = 0; i < wall.paths.size(); ++i) {
        if (i < wall.body_path_count) {
            ExtrusionPath path(erSupportMaterial, flow.mm3_per_mm(), flow.width(), flow.height());
            path.polyline = std::move(wall.paths[i]);
            fills.append(std::move(path));
        } else {
            ExtrusionPathOriented tine(tine_role, tine_flow.mm3_per_mm(), tine_flow.width(), tine_flow.height());
            tine.polyline = std::move(wall.paths[i]);
            fills.append(std::move(tine));
        }
    }
    // Keep a single-material wall and its tines together in printing order.
    if (ordered)
        accepted.fills.append(std::move(ordered_wall));
}

struct SwaySettings {
    double grip_from;
    double tine_spacing;
    double depth_ratio;
};

struct SwaySite {
    Point face;
    Vec2d outward;
    size_t face_top;
};

Vec2d contour_normal(const Line &edge, bool counterclockwise)
{
    const Vec2d normal = edge.normal().cast<double>();
    return counterclockwise ? normal : -normal;
}

std::optional<Point> find_sway_face(const Layer &layer, const Point &position, const Vec2d &outward, double reach)
{
    const Line probe(displaced(position, outward, -reach), displaced(position, outward, reach));
    std::optional<Point> closest;
    for (const ExPolygon &slice : layer.lslices) {
        const Polygon &contour = slice.contour;
        const bool counterclockwise = contour.is_counter_clockwise();
        const Points &points = contour.points;
        for (size_t i = 0; i < points.size(); ++i) {
            const Line edge(points[i], points[(i + 1) % points.size()]);
            const Vec2d normal = contour_normal(edge, counterclockwise);
            Point crossing;
            if (normal.dot(outward) < sway_face_alignment * normal.norm() || !probe.intersection(edge, &crossing))
                continue;
            const double distance = (crossing - position).cast<double>().norm();
            if (!closest || distance < reach) {
                closest = crossing;
                reach = distance;
            }
        }
    }
    return closest;
}

Polygon sway_outline(const Line &rail, const Vec2d &outward, double half_width, double end_clearance)
{
    const Vec2d across(-outward.y(), outward.x());
    const Point start = displaced(rail.a, outward, -end_clearance);
    const Point end = displaced(rail.b, outward, end_clearance);
    return Polygon({displaced(start, across, -half_width), displaced(end, across, -half_width),
                    displaced(end, across, half_width), displaced(start, across, half_width)});
}

std::vector<WallLayer> build_sway_rib(const PrintObject &object, const SwaySite &site, const SwaySettings &settings,
    const std::vector<Flow> &flows, const ExPolygons &bed, const FinSupportRegions &regions,
    const std::vector<AcceptedLayer> &accepted, double height_limit, const TineMaterial &tines)
{
    const auto layers = object.layers();
    size_t top = site.face_top;
    const double top_limit = std::min(height_limit, layers[top]->print_z - sway_top_gap);
    while (top > 0 && layers[top]->print_z > top_limit + EPSILON)
        --top;
    const double height = layers[top]->print_z;
    if (height < sway_min_face_height - sway_top_gap - EPSILON || settings.grip_from >= height)
        return {};
    const double clearance = std::max(layer_clearance(object.config(), false), layer_clearance(object.config(), true));
    if (clearance + scale_(0.01) > scale_(sway_max_tine_span))
        return {};

    // Trace an upright face from the top down. If the part recedes, keep the
    // brace standing on the plate and count only rows with a real contact.
    std::vector<Point> edge_positions(top + 1);
    std::vector<bool> face_aligned(top + 1);
    Point position = site.face;
    double face_height = 0.;
    for (size_t i = site.face_top + 1; i-- > 0;) {
        if (i % 32 == 0)
            check_cancellation(object);
        const double rise = i < site.face_top ? layers[i + 1]->slice_z - layers[i]->slice_z : layers[i]->height;
        const double reach = scale_(std::min(sway_max_lean * rise + 0.01, 0.45 * flows[i].spacing()));
        const auto surface = find_sway_face(*layers[i], position, site.outward, reach);
        if (surface) {
            position = *surface;
            face_height += layers[i]->height;
        }
        if (i <= top) {
            edge_positions[i] = position;
            face_aligned[i] = surface.has_value();
        }
    }
    if (face_height + EPSILON < sway_min_face_height)
        return {};

    const Vec2d across(-site.outward.y(), site.outward.x());
    const double depth_at_bed = std::clamp(height * settings.depth_ratio, 8., 60.);
    const double thickness = scale_(std::min(2.4, 1.2 + 0.004 * height));
    const Polygons no_blockers;
    std::vector<WallLayer> rib;
    rib.reserve(top + 1);
    double next_tine = std::max(settings.grip_from, sway_foot_height + 0.5);
    double first_grip = height;
    size_t planned_tines = 0;
    size_t placed_tines = 0;
    for (size_t i = 0; i <= top; ++i) {
        if (i % 32 == 0)
            check_cancellation(object);
        const Layer &layer = *layers[i];
        const double width = flows[i].scaled_width();
        const double spacing = scale_(flows[i].spacing());
        const bool foot = i == 0 || layer.print_z <= sway_foot_height + EPSILON;
        const double margin = foot ? sway_foot_margin : 0.;
        const double taper = layer.bottom_z() / height;
        const double depth = scale_(depth_at_bed + taper * (4. - depth_at_bed) + margin);
        const double face_offset = 0.5 * width + clearance + scale_(0.01);
        const Point start = displaced(edge_positions[i], site.outward, face_offset);
        const Line rail(start, displaced(start, site.outward, depth));
        const int paths = std::max(2, int(std::round((thickness + 2. * scale_(margin)) / spacing)));
        const double outer_rail = 0.5 * (paths - 1) * spacing;
        const double half_width = outer_rail + 0.5 * width;
        const Polygons &blockers = i < regions.blockers.size() ? regions.blockers[i] : no_blockers;
        const Polygons &occupied = accepted[i].footprint;
        WallLayer section;
        section.footprint = {sway_outline(rail, site.outward, half_width, 0.5 * width)};
        if (!diff(section.footprint, bed).empty() || overlaps(section.footprint, blockers) ||
            !intersection(layer.lslices, Polygons{sway_outline(rail, site.outward, half_width + clearance, 0.5 * width + clearance)}).empty() ||
            overlaps(occupied, Polygons{sway_outline(rail, site.outward, half_width + scale_(sway_clearance),
                                                     0.5 * width + scale_(sway_clearance))}))
            return {};

        section.paths.reserve(paths + 1);
        for (int j = 0; j < paths; ++j) {
            const double offset = j * spacing - outer_rail;
            section.paths.emplace_back(displaced(rail.a, across, offset), displaced(rail.b, across, offset));
        }
        section.body_path_count = section.paths.size();
        if (!foot && layer.print_z + EPSILON >= next_tine) {
            ++planned_tines;
            next_tine += settings.tine_spacing;
            if (face_aligned[i] && tines.printable_at(layer.print_z)) {
                const double tine_width = tines.flow(i, flows[i]).scaled_width();
                const Point root = displaced(start, site.outward, 0.3 * width);
                const Point tip = displaced(edge_positions[i], site.outward, 0.45 * tine_width);
                const Polygons *previous_support = tines.uses_interface() ? &rib.back().footprint : nullptr;
                if ((root - tip).cast<double>().dot(site.outward) > 0. &&
                    add_tine(section, Polyline(root, tip), tine_width, layer, tines.bed(bed), blockers, occupied, previous_support)) {
                    ++placed_tines;
                    first_grip = std::min(first_grip, layer.print_z);
                }
            }
        }
        rib.push_back(std::move(section));
    }

    // Reject a largely unattached rib even when its base fits on the plate.
    const double stilt = first_grip - std::max(sway_foot_height, settings.grip_from);
    if (placed_tines < 3 || placed_tines < 0.3 * planned_tines || stilt > std::min(40., 0.4 * height) + EPSILON)
        return {};
    return rib;
}

void add_sway_braces(const PrintObject &object, const std::vector<Flow> &flows, const ExPolygons &bed,
                     const FinSupportRegions &regions, std::vector<AcceptedLayer> &accepted, double height_limit,
                     const TineMaterial &tines)
{
    const auto &config = object.config();
    const SwaySettings settings{config.support_sway_brace_grip_from.value, config.support_sway_brace_tine_spacing.value,
                               config.support_sway_brace_depth.value / 100.};
    if (!(settings.grip_from >= 0. && settings.grip_from <= 2000. &&
          settings.tine_spacing >= 2. && settings.tine_spacing <= 30. &&
          settings.depth_ratio >= 0.05 && settings.depth_ratio <= 0.5) || bed.empty())
        return;

    const auto layers = object.layers();
    const double min_face_top = std::max(sway_min_face_height, 0.4 * layers.back()->print_z);
    double next_face_height = std::min(height_limit + sway_top_gap, layers.back()->print_z);
    const double sample_step = std::max(5., (next_face_height - min_face_top) / 8.);
    std::vector<Vec2d> directions;
    for (size_t i = layers.size(); i-- > 0 && directions.size() < 4;) {
        const Layer &layer = *layers[i];
        if (layer.print_z + EPSILON < min_face_top)
            break;
        if (layer.print_z > next_face_height + EPSILON)
            continue;
        check_cancellation(object);
        next_face_height = layer.print_z - sample_step;

        Lines faces;
        for (const ExPolygon &slice : layer.lslices) {
            const bool counterclockwise = slice.contour.is_counter_clockwise();
            for (Line edge : slice.contour.lines()) {
                if (edge.length() < std::max(scale_(2.), 3. * flows[i].scaled_width()))
                    continue;
                if (!counterclockwise)
                    edge.reverse();
                faces.push_back(edge);
            }
        }
        const auto widest = faces.begin() + std::min<size_t>(32, faces.size());
        std::partial_sort(faces.begin(), widest, faces.end(), [](const Line &a, const Line &b) { return a.length() > b.length(); });
        for (auto face = faces.begin(); face != widest && directions.size() < 4; ++face) {
            const Vec2d outward = face->normal().cast<double>().normalized();
            if (std::any_of(directions.begin(), directions.end(), [&](const Vec2d &direction) { return direction.dot(outward) > 0.5 + EPSILON; }))
                continue;

            const double length = face->length();
            const int columns = std::clamp(int(std::round(length / scale_(100.))), 1, 4);
            bool fitted = false;
            for (int column = 0; column < columns; ++column) {
                const double position = (column + 0.5) / columns;
                for (double nudge : {0., 3., -3., 6., -6.}) {
                    const double offset = position + scale_(nudge) / length;
                    if (offset <= 0. || offset >= 1.)
                        continue;
                    const SwaySite site{lerp(face->a, face->b, offset), outward, i};
                    auto rib = build_sway_rib(object, site, settings, flows, bed, regions, accepted, height_limit, tines);
                    if (rib.empty())
                        continue;
                    for (size_t z = 0; z < rib.size(); ++z)
                        append_wall(accepted[z], std::move(rib[z]), flows[z], tines, z);
                    fitted = true;
                    break;
                }
            }
            if (fitted)
                directions.push_back(outward);
        }
    }
}

struct FinContactLayer {
    size_t top;
    double seat_margin;
    ExPolygons regions;
    Polygons keepout;
};

bool plan_fin_walls(const PrintObject &object, const FinSupportRegions &regions, const std::vector<Flow> &flows,
    const ExPolygons &bed, double height_limit, const TineMaterial &tines, bool extend_walls,
    std::vector<AcceptedLayer> &accepted)
{
    const auto layers = object.layers();
    const auto &config = object.config();
    accepted = std::vector<AcceptedLayer>(layers.size());
    std::vector<Polygons> coverage_by_layer(layers.size());
    const double z_gap = std::max(0., config.support_top_z_distance.value);
    const size_t enforced_layers = size_t(std::max(0, config.enforce_support_layers.value));
    const double sliver_area = scale_(0.015) * scale_(0.015);

    const auto place_contact = [&](const ExPolygon &region, size_t top, double seat_margin, const Polygons &keepout) {
        const double width = flows[top].scaled_width();
        Polygons &covered = coverage_by_layer[top];
        if (sufficiently_covered(region, covered, width))
            return true;
        const ExPolygons remaining = diff_ex(region, union_ex(covered));
        const Lines edges = region.contour.lines();
        const auto longest = std::max_element(edges.begin(), edges.end(), [](const Line &a, const Line &b) {
            return a.length() < b.length();
        });
        if (longest == edges.end())
            return false;
        const Vec2d direction = (longest->b - longest->a).cast<double>();
        const double heading = std::atan2(direction.y(), direction.x());
        const std::array<double, 6> angles{heading, heading + PI * 0.5, 0., PI * 0.5, heading + PI * 0.25, heading - PI * 0.25};

        for (int attempt = 0; attempt < (extend_walls ? int(2 * angles.size()) : 4); ++attempt) {
            const double angle = angles[attempt / 2];
            std::vector<FinWall> walls;
            Polygons trial_coverage = covered;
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
                const coord_t extension = extend_walls ? coord_t(scale_(2. * fin_pitch)) : 1;
                const Polyline scan(Point(bounds.min.x() - extension, y), Point(bounds.max.x() + extension, y));
                Polylines segments = intersection_pl(scan, rotated);
                // A short contact in a recess can use a longer wall on the
                // open side. Keep its tip under the part of the contact it serves.
                if (extend_walls && !segments.empty())
                    segments = {scan};
                for (Polyline &segment : segments) {
                    segment.rotate(angle);
                    for (const Polyline &clear : diff_pl(segment, keepout)) {
                        if (clear.length() < std::max(scale_(1.2), 3. * width) ||
                            (extend_walls && intersection_pl(clear, ExPolygons{region}).empty()))
                            continue;
                        FinWall wall = build_wall(object, Line(clear.front(), clear.back()), top, flows,
                                                  bed, regions, accepted, walls, tines);
                        if (!wall.layers.empty()) {
                            polygons_append(trial_coverage, wall.coverage);
                            walls.push_back(std::move(wall));
                        }
                    }
                }
            }
            if (!sufficiently_covered(region, trial_coverage, width))
                continue;

            covered = union_(trial_coverage);
            for (FinWall &wall : walls)
                for (size_t z = 0; z < wall.layers.size(); ++z) {
                    if (extend_walls && z < top)
                        polygons_append(coverage_by_layer[z], wall.coverage);
                    append_wall(accepted[z], std::move(wall.layers[z]), flows[z], tines, z);
                }
            return true;
        }
        return false;
    };

    size_t projected_layers = 0;
    Polygons lower_keepout;
    double seat_margin = 0.;
    std::vector<FinContactLayer> delayed_contacts;
    for (size_t i = 1; i < regions.overhangs.size(); ++i) {
        check_cancellation(object);
        if (regions.overhangs[i].empty())
            continue;
        const ExPolygons overhangs_on_layer = union_ex(regions.overhangs[i]);
        std::optional<Polygons> supported_area;
        const auto forced = [&](const ExPolygon &region) {
            return i < enforced_layers || (i < regions.enforcers.size() && overlaps(to_polygons(region), regions.enforcers[i]));
        };
        const auto redundant_fin = [&](const ExPolygon &region) {
            if (!config.support_remove_small_overhang.value || forced(region))
                return false;
            if (!supported_area)
                supported_area = bead_supported_area(*layers[i], *layers[i - 1]);
            return area(diff_ex(region, *supported_area)) < sliver_area;
        };

        const double contact_z = layers[i]->bottom_z();
        const double top_limit = contact_z - z_gap;
        size_t end = i;
        while (end > 0 && layers[end - 1]->print_z > top_limit + EPSILON)
            --end;
        if (end == 0) {
            if (std::all_of(overhangs_on_layer.begin(), overhangs_on_layer.end(), redundant_fin))
                continue;
            return false;
        }
        if (layers[end - 1]->print_z > height_limit ||
            contact_z - layers[end - 1]->print_z > z_gap + layers[end]->height + EPSILON)
            return false;
        const size_t top = end - 1;

        // The narrow opening layout uses the clearance of the two rails at
        // body height and adds the single tip separately for each contact.
        const size_t projection_end = extend_walls ? top : end;
        for (; projected_layers < projection_end; ++projected_layers) {
            const size_t z = projected_layers;
            const bool foot = z == 0 || layers[z]->print_z <= foot_height + EPSILON;
            const double lateral = scale_((!extend_walls || foot ? 1. : 0.5) * flows[z].spacing());
            const double wall_radius = flows[z].scaled_width() * 0.5 + lateral +
                layer_clearance(config, z == 0) + scale_(0.02);
            seat_margin = std::max(seat_margin, wall_radius);
            polygons_append(lower_keepout, offset(layers[z]->lslices, wall_radius));
            lower_keepout = union_(lower_keepout);
        }

        if (!extend_walls) {
            for (const ExPolygon &region : overhangs_on_layer)
                if (!place_contact(region, top, seat_margin, lower_keepout) && !redundant_fin(region))
                    return false;
            continue;
        }

        const double width = flows[top].scaled_width();
        const double tip_margin = 0.5 * width + layer_clearance(config, top == 0) + scale_(0.02) +
            (top == 0 ? scale_(flows[top].spacing()) : 0.);
        FinContactLayer targets{top, seat_margin, {}, lower_keepout};
        polygons_append(targets.keepout, offset(layers[top]->lslices, tip_margin));
        targets.keepout = union_(targets.keepout);
        for (const ExPolygon &region : overhangs_on_layer) {
            if (forced(region)) {
                targets.regions.push_back(region);
            } else if (!redundant_fin(region)) {
                // Build-plate-only supports can reach the exposed portion of
                // this contact. Drop sub-bead remnants with small-overhang removal.
                for (ExPolygon &patch : diff_ex(region, targets.keepout))
                    if (patch.area() >= width * width && !offset_ex(ExPolygons{patch}, -0.1 * width).empty())
                        targets.regions.emplace_back(std::move(patch));
            }
        }
        if (!targets.regions.empty())
            delayed_contacts.emplace_back(std::move(targets));
    }

    // Seat the tallest walls first so nearby lower contacts can reuse them.
    for (auto iter = delayed_contacts.rbegin(); iter != delayed_contacts.rend(); ++iter)
        for (const ExPolygon &region : iter->regions)
            if (!place_contact(region, iter->top, iter->seat_margin, iter->keepout))
                return false;
    return !extend_walls || !delayed_contacts.empty();
}

} // namespace

bool generate_fin_support_walls(PrintObject &object, const FinSupportRegions &regions)
{
    const bool overhangs = std::any_of(regions.overhangs.begin(), regions.overhangs.end(), [](const Polygons &p) { return !p.empty(); });
    const bool sway_braces = uses_sway_braces(object);
    if (!overhangs && !sway_braces)
        return true;
    const auto layers = object.layers();
    // This generator seats the walls on the build plate, so it needs an
    // object layer grid starting at the bed.
    if (layers.empty() || layers.front()->bottom_z() > EPSILON)
        return !overhangs;
    const auto &config = object.config();
    const int base_filament = config.support_filament.value;
    const int interface_filament = config.support_interface_filament.value;
    const auto extruder = fin_support_extruder(object, base_filament);
    const ExPolygons bed = available_bed(object, extruder);
    if (bed.empty())
        return !overhangs;

    std::vector<Flow> flows;
    flows.reserve(layers.size());
    for (size_t i = 0; i < layers.size(); ++i)
        flows.push_back(fin_layer_flow(object, *layers[i], i == 0, extruder, frSupportMaterial));
    const auto &print_config = object.print()->config();
    const double height_limit = fin_printable_height(print_config, extruder);
    TineMaterial tines;
    std::optional<size_t> interface_extruder;
    if (interface_filament > 0 && interface_filament != base_filament) {
        interface_extruder = fin_support_extruder(object, interface_filament);
        tines.interface_bed = available_bed(object, interface_extruder);
        tines.interface_height = fin_printable_height(print_config, interface_extruder);
        tines.interface_flows.reserve(layers.size());
        for (const Layer *layer : layers)
            tines.interface_flows.push_back(fin_layer_flow(object, *layer, false, interface_extruder, frSupportMaterialInterface));
    }
    std::vector<AcceptedLayer> accepted;
    if (!plan_fin_walls(object, regions, flows, bed, height_limit, tines, false, accepted) &&
        (!config.support_on_build_plate_only.value || !config.support_remove_small_overhang.value ||
         !plan_fin_walls(object, regions, flows, bed, height_limit, tines, true, accepted)))
        return false;

    if (sway_braces) {
        if (tines.uses_interface())
            tines.interface_bed = available_bed(object, interface_extruder, true);
        add_sway_braces(object, flows, available_bed(object, extruder, true), regions, accepted, height_limit, tines);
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
