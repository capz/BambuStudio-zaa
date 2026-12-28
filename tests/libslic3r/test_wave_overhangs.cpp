// Wave geometry regression cases adapted from PrusaSlicer-WaveOverhangs.
// Copyright (c) Prusa Research 2026. AGPLv3 or later.
#include <catch2/catch.hpp>

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Preset.hpp"
#include "libslic3r/PerimeterGenerator.hpp"
#include "libslic3r/GCode.hpp"
#include "libslic3r/GCode/GCodeEditor.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include <boost/filesystem.hpp>
#include <fstream>
#include "libslic3r/WaveOverhangs.hpp"

using namespace Slic3r;

namespace {
ExPolygon rectangle(double x0, double y0, double x1, double y1)
{
    return ExPolygon{ Polygon::new_scale({ { x0, y0 }, { x1, y0 }, { x1, y1 }, { x0, y1 } }) };
}

size_t path_count(const std::vector<ExtrusionPaths> &regions)
{
    size_t count = 0;
    for (const auto &region : regions)
        count += region.size();
    return count;
}

std::tuple<std::vector<ExtrusionPaths>, Polygons> waves(
    ExPolygons area, const Polygons &support,
    WaveOverhangPattern pattern = WaveOverhangPattern::Smart, bool replace_bridges = false)
{
    return WaveOverhangs::generate(std::move(area), support, 2, 1, 0.1, 0.7,
        pattern, 1.0, 0.75, Flow(1.f, 1.f, 1.f), scale_(0.01), replace_bridges);
}
}

TEST_CASE("Wave propagation requires an anchor and an unsupported region", "[WaveOverhangs]")
{
    const ExPolygon area = rectangle(0, 0, 60, 30);
    SECTION("No lower-layer anchor leaves ordinary slicing intact") {
        const auto [paths, filled] = waves({ area }, {});
        CHECK(paths.empty());
        CHECK(filled.empty());
    }
    SECTION("Fully supported geometry does not become wave material") {
        const auto [paths, filled] = waves({ area }, to_polygons(area));
        CHECK(paths.empty());
        CHECK(filled.empty());
    }
    SECTION("A supported edge seeds non-reversible fronts") {
        const auto [regions, filled] = waves({ area }, to_polygons(rectangle(0, 0, 20, 30)));
        REQUIRE_FALSE(regions.empty());
        CHECK_FALSE(filled.empty());
        for (const auto &region : regions)
            for (const ExtrusionPath &path : region) {
                CHECK(path.is_wave_overhang);
                CHECK_FALSE(path.can_reverse());
                CHECK(path.length() > 0);
            }
    }
}

TEST_CASE("Unseeded islands are never claimed by a nearby wave region", "[WaveOverhangs]")
{
    const ExPolygon seeded = rectangle(0, 0, 60, 30);
    const ExPolygon unseeded = rectangle(75, 0, 95, 30);
    const auto [regions, filled] = waves({ seeded, unseeded }, to_polygons(rectangle(0, 0, 20, 30)));
    REQUIRE_FALSE(regions.empty());
    REQUIRE_FALSE(filled.empty());
    CHECK(intersection(filled, to_polygons(unseeded)).empty());
    for (const auto &region : regions)
        for (const ExtrusionPath &path : region)
            CHECK(intersection_pl(Polylines{path.polyline}, to_polygons(unseeded)).empty());
}

TEST_CASE("Wave paths and their coverage mask preserve holes", "[WaveOverhangs]")
{
    ExPolygon area = rectangle(0, 0, 50, 30);
    area.holes.emplace_back(rectangle(18, 8, 32, 22).contour);
    area.holes.back().make_clockwise();
    const Polygons hole{rectangle(18, 8, 32, 22).contour};
    const auto [regions, filled] = waves({ area }, to_polygons(rectangle(0, 0, 14, 30)), WaveOverhangPattern::ZigZag);
    REQUIRE_FALSE(regions.empty());
    REQUIRE_FALSE(filled.empty());
    CHECK(intersection(filled, hole).empty());
    for (const auto &region : regions)
        for (const ExtrusionPath &path : region) {
            CHECK(intersection_pl(Polylines{path.polyline}, hole).empty());
            // Check the physical bead, not only its center line. Geometry uses scaled coordinates.
            const Polygons bead_overlap = intersection(path.polygons_covered_by_width(), hole);
            INFO("width=" << path.width << ", shell=" << path.is_wave_overhang_shell
                << ", bead overlap mm^2=" << Slic3r::area(bead_overlap) * SCALING_FACTOR * SCALING_FACTOR);
            CHECK(bead_overlap.empty());
        }
}

TEST_CASE("Zigzag connects adjacent fronts while preserving wave coverage", "[WaveOverhangs]")
{
    const ExPolygons area{rectangle(0, 0, 60, 30)};
    const Polygons support = to_polygons(rectangle(0, 0, 20, 30));
    const auto [monotonic, monotonic_filled] = waves(area, support, WaveOverhangPattern::Monotonic);
    const auto [zigzag, zigzag_filled] = waves(area, support, WaveOverhangPattern::ZigZag);
    REQUIRE_FALSE(monotonic.empty());
    REQUIRE_FALSE(zigzag.empty());
    CHECK(path_count(zigzag) < path_count(monotonic));
    CHECK(Slic3r::area(monotonic_filled) == Approx(Slic3r::area(zigzag_filled)).epsilon(0.001));
}

TEST_CASE("Bridge-friendly spans are replaced only when requested", "[WaveOverhangs]")
{
    const ExPolygons area{rectangle(0, 0, 60, 20)};
    Polygons support = to_polygons(rectangle(0, 0, 20, 20));
    append(support, to_polygons(rectangle(40, 0, 60, 20)));
    const auto [ordinary, ordinary_filled] = waves(area, support);
    CHECK(ordinary.empty());
    CHECK(ordinary_filled.empty());
    const auto [replacement, replacement_filled] = waves(area, support, WaveOverhangPattern::Smart, true);
    REQUIRE_FALSE(replacement.empty());
    CHECK_FALSE(replacement_filled.empty());
}

TEST_CASE("Wave extrusion behavior survives copying and clipping", "[WaveOverhangs]")
{
    ExtrusionPath original(erOverhangPerimeter, 0.1, 0.4f, 0.2f);
    original.polyline = Polyline{Point::new_scale(0, 0), Point::new_scale(10, 0)};
    original.is_wave_overhang = true;
    original.is_wave_overhang_shell = true;
    original.set_reverse();
    const auto check_metadata = [](const ExtrusionPath &path) {
        CHECK(path.is_wave_overhang);
        CHECK(path.is_wave_overhang_shell);
        CHECK_FALSE(path.can_reverse());
    };
    ExtrusionPath copied(original);
    check_metadata(copied);
    ExtrusionPath moved(std::move(copied));
    check_metadata(moved);
    ExtrusionPath assigned;
    assigned = original;
    check_metadata(assigned);
    assigned = std::move(moved);
    check_metadata(assigned);
    CHECK_FALSE(original.polygons_covered_by_spacing().empty());
    check_metadata(ExtrusionPath(original.polyline, original));
    check_metadata(ExtrusionPath(Polyline(original.polyline), original));

    ExtrusionEntityCollection clipped;
    original.intersect_expolygons({rectangle(2, -1, 8, 1)}, &clipped);
    REQUIRE(clipped.entities.size() == 1);
    const auto *path = dynamic_cast<const ExtrusionPath *>(clipped.entities.front());
    REQUIRE(path != nullptr);
    check_metadata(*path);
    CHECK(unscale<double>(path->length()) == Approx(6.));

    ExtrusionPath ordinary(original);
    ordinary.is_wave_overhang = false;
    ordinary.is_wave_overhang_shell = false;
    CHECK_FALSE(original.can_merge(ordinary));
    ordinary.is_wave_overhang = true;
    CHECK_FALSE(original.can_merge(ordinary));

    ExtrusionPath closed(original);
    closed.polyline = rectangle(0, 0, 10, 10).contour.split_at_first_point();
    ExtrusionLoop loop(ExtrusionPaths{closed});
    loop.split_at(Point::new_scale(5, 0), false);
    REQUIRE_FALSE(loop.paths.empty());
    for (const auto &part : loop.paths)
        check_metadata(part);
}

TEST_CASE("Wave options default to opt-in and round-trip process settings", "[WaveOverhangs][Config]")
{
    const auto defaults = DynamicPrintConfig::full_print_config();
    CHECK_FALSE(defaults.opt_bool("wave_overhangs"));
    CHECK_FALSE(defaults.opt_bool("wave_overhangs_instead_of_bridges"));
    CHECK(defaults.opt_bool("support_remaining_areas_after_wave_overhangs"));
    CHECK(defaults.opt_int("wave_overhang_outer_perimeters") == 1);
    CHECK(defaults.opt_float("wave_overhang_minimum_width") == Approx(0.7));
    CHECK(defaults.opt_float("wave_overhang_perimeter_overlap") == Approx(0.1));
    CHECK(defaults.opt_enum<WaveOverhangPattern>("wave_overhang_pattern") == WaveOverhangPattern::Smart);
    CHECK(defaults.opt_float("wave_overhang_line_spacing") == Approx(0.35));
    CHECK(defaults.opt_float("wave_overhang_line_width") == Approx(0.4));
    CHECK(defaults.opt_float("wave_overhang_flow_ratio") == Approx(1.));
    CHECK(defaults.opt_float("wave_overhang_print_speed") == Approx(2.));
    CHECK(defaults.opt_float("wave_overhang_travel_speed") == Approx(40.));
    CHECK(defaults.opt_int("wave_overhang_fan_speed") == 100);

    DynamicPrintConfig config;
    const std::pair<const char *, const char *> settings[] = {
        {"wave_overhangs", "1"}, {"wave_overhangs_instead_of_bridges", "1"},
        {"wave_overhang_outer_perimeters", "2"}, {"wave_overhang_minimum_width", "0.8"},
        {"wave_overhang_perimeter_overlap", "0.06"}, {"wave_overhang_pattern", "monotonic"},
        {"wave_overhang_line_spacing", "0.32"}, {"wave_overhang_line_width", "0.38"},
        {"wave_overhang_flow_ratio", "1.1"}, {"wave_overhang_print_speed", "3"},
        {"wave_overhang_travel_speed", "45"}, {"wave_overhang_fan_speed", "90"},
        {"support_remaining_areas_after_wave_overhangs", "0"}
    };
    for (const auto &[key, value] : settings)
        config.set_deserialize_strict(key, value);
    FullPrintConfig applied;
    applied.apply(config);
    DynamicPrintConfig roundtrip;
    roundtrip.apply(applied);
    for (const auto &[key, value] : settings) {
        INFO(key);
        const auto &process_keys = Preset::print_options();
        CHECK(std::find(process_keys.begin(), process_keys.end(), key) != process_keys.end());
        CHECK(roundtrip.opt_serialize(key) == config.opt_serialize(key));
    }
    CHECK(applied.wave_overhang_pattern.value == WaveOverhangPattern::Monotonic);
    CHECK(applied.wave_overhang_minimum_width.value == Approx(0.8));
}

TEST_CASE("Wave settings reject unsafe numeric values", "[WaveOverhangs][Config]")
{
    const std::pair<const char *, const char *> invalid[] = {
        {"wave_overhang_outer_perimeters", "0"}, {"wave_overhang_line_spacing", "-0.1"},
        {"wave_overhang_line_width", "-0.1"}, {"wave_overhang_flow_ratio", "0"},
        {"wave_overhang_print_speed", "-1"}, {"wave_overhang_travel_speed", "-1"},
        {"wave_overhang_print_speed", "0"}, {"wave_overhang_travel_speed", "0"},
        {"wave_overhang_fan_speed", "101"}
    };
    for (const auto &[key, value] : invalid) {
        INFO(key);
        auto config = DynamicPrintConfig::full_print_config();
        config.set_deserialize_strict(key, value);
        CHECK(config.validate().count(key) == 1);
    }
}


TEST_CASE("Both wall engines replace infill only where anchored waves succeed", "[WaveOverhangs]")
{
    const bool arachne = GENERATE(false, true);
    const bool enabled = GENERATE(false, true);
    const bool with_hole = GENERATE(false, true);
    INFO("Arachne=" << arachne << ", waves=" << enabled << ", hole=" << with_hole);
    PrintRegionConfig region;
    PrintObjectConfig object;
    PrintConfig print;
    region.wall_loops.value = 3;
    region.wave_overhangs.value = enabled;
    region.wave_overhang_outer_perimeters.value = with_hole ? 2 : 1;
    object.top_one_wall_type.value = TopOneWallType::None;
    const ExPolygons lower{rectangle(0, 0, 20, 30)};
    ExPolygons upper{rectangle(0, 0, 60, 30)};
    const Polygons hole{rectangle(32, 8, 42, 22).contour};
    if (with_hole) {
        upper.front().holes.emplace_back(hole.front());
        upper.front().holes.back().make_clockwise();
    }
    SurfaceCollection slices, fills;
    slices.append(upper, stInternal);
    ExtrusionEntityCollection loops, gaps;
    ExPolygons no_overlap;
    Polygons coverage;
    std::vector<LoopNode> loop_nodes;
    const PerimeterRegions perimeter_regions;
    PerimeterGenerator generator(&slices, 0.2, Flow(0.45f, 0.2f, 0.4f), &region, &object, &print,
        0.4f, false, false, &loops, &gaps, &fills, &no_overlap, &loop_nodes);
    generator.layer_id = 1;
    generator.lower_slices = &lower;
    generator.upper_slices = &upper;
    generator.perimeter_regions = &perimeter_regions;
    generator.wave_overhang_filled_area = &coverage;
    if (arachne)
        generator.process_arachne();
    else
        generator.process_classic();
    REQUIRE_FALSE(loops.empty());

    const ExtrusionEntityCollection flattened = loops.flatten();
    Polylines wave_lines, kept_lines;
    bool retained_shell = false;
    const auto collect_path = [&](const ExtrusionPath &path) {
        if (path.is_wave_overhang && !path.is_wave_overhang_shell)
            wave_lines.emplace_back(path.polyline);
        if (path.perimeter_index >= 0 && path.perimeter_index < region.wave_overhang_outer_perimeters.value)
            kept_lines.emplace_back(path.polyline);
        retained_shell |= path.is_wave_overhang_shell;
    };
    for (const auto *entity : flattened.entities) {
        if (const auto *path = dynamic_cast<const ExtrusionPath *>(entity))
            collect_path(*path);
        else if (const auto *loop = dynamic_cast<const ExtrusionLoop *>(entity))
            for (const auto &path : loop->paths)
                collect_path(path);
        else if (const auto *multi = dynamic_cast<const ExtrusionMultiPath *>(entity))
            for (const auto &path : multi->paths)
                collect_path(path);
    }
    if (with_hole) {
        CHECK(intersection(coverage, hole).empty());
        CHECK(intersection_pl(wave_lines, hole).empty());
        CHECK(intersection(to_polygons(fills.surfaces), hole).empty());
        // Both requested wall shells must survive around the inner boundary,
        // including the second shell's ordinary inner-wall extrusion role.
        const Polylines around_hole = intersection_pl(kept_lines, offset(hole, float(scale_(1.2))));
        double retained_length = 0.;
        for (const auto &line : around_hole)
            retained_length += unscale<double>(line.length());
        CHECK(retained_length > 2. * hole.front().length() * SCALING_FACTOR);
    }
    if (enabled) {
        REQUIRE_FALSE(wave_lines.empty());
        CHECK_FALSE(coverage.empty());
        CHECK(retained_shell);
        // Ordinary fill must not print again over a successful wave front.
        CHECK(intersection_pl(wave_lines, to_polygons(fills.surfaces)).empty());
        CHECK(intersection_pl(wave_lines, no_overlap).empty());
    } else {
        CHECK(wave_lines.empty());
        CHECK(coverage.empty());
        CHECK_FALSE(retained_shell);
        CHECK_FALSE(fills.empty());
    }
}

TEST_CASE("Wave cooling overrides disabled bridge cooling and restores the layer fan", "[WaveOverhangs]")
{
    PrintConfig config;
    config.enable_overhang_bridge_fan.values = {false};
    config.fan_min_speed.values = {20};
    config.fan_max_speed.values = {20};
    config.close_fan_the_first_x_layers.values = {0};
    config.full_fan_speed_layer.values = {0};
    config.reduce_fan_stop_start_freq.values = {true};
    GCode generator;
    generator.apply_print_config(config);
    generator.writer().set_extruders({0});
    GCodeEditor editor(generator);
    bool not_set_additional_fan = false;
    std::vector<PerExtruderAdjustments> adjustments;
    std::string source = ";_WAVE_FAN_START90\nG1 X10 Y0 E1 F120\n;_WAVE_FAN_END\nG1 X20 Y0 E2 F600\n";
    std::string parsed = editor.process_layer(std::move(source), not_set_additional_fan, 5,
        adjustments, {}, true, false);
    const std::string output = editor.write_layer_gcode(parsed, not_set_additional_fan, 5, 120.f, adjustments);
    const std::string wave_command = GCodeWriter::set_fan(config.gcode_flavor, 90);
    const std::string baseline_command = GCodeWriter::set_fan(config.gcode_flavor, 20);
    const auto wave_pos = output.find(wave_command);
    REQUIRE(wave_pos != std::string::npos);
    CHECK(output.find(baseline_command, wave_pos + wave_command.size()) != std::string::npos);
    CHECK(output.find("_WAVE_FAN_") == std::string::npos);
    CHECK(output.find("G1 X10 Y0 E1 F120") != std::string::npos);
}


TEST_CASE("Exported waves honor speed flow cooling and ordinary travel restoration", "[WaveOverhangs][GCode]")
{
    const bool arachne = GENERATE(false, true);
    INFO("Arachne=" << arachne);
    struct Metrics {
        double wave_extrusion = 0.;
        size_t wave_moves = 0;
        bool wave_travel = false;
        bool restored_travel = false;
        bool restored_fan = false;
    };
    const auto export_metrics = [arachne](double flow_ratio) {
        auto config = DynamicPrintConfig::full_print_config();
        // Enum-vector clones from static config lack the schema's serialization
        // map. Build schema-backed options while preserving their default values,
        // as the app's config loader does before exporting the config block.
        for (const auto &key : config.keys()) {
            const auto *definition = print_config_def.get(key);
            if (definition->type == coEnums) {
                std::unique_ptr<ConfigOption> option(definition->create_default_option());
                option->set(config.option(key));
                config.set_key_value(key, option.release());
            }
        }
        // Static print defaults omit dynamic filament overrides. The app supplies
        // these through its filament preset before mapping filament variants.
        for (const auto &key : Preset::filament_options()) {
            INFO(key);
            REQUIRE(config.option(key, true) != nullptr);
        }
        config.set_deserialize_strict({
            {"wall_generator", arachne ? "arachne" : "classic"},
            {"wave_overhangs", "1"}, {"wave_overhang_print_speed", "7"},
            {"wave_overhang_travel_speed", "13"}, {"wave_overhang_fan_speed", "90"},
            {"wall_loops", "3"}, {"travel_speed", "150"},
            {"layer_height", "0.2"}, {"initial_layer_print_height", "0.2"},
            {"enable_overhang_bridge_fan", "0"}, {"fan_min_speed", "20"}, {"fan_max_speed", "20"},
            {"close_fan_the_first_x_layers", "0"}, {"full_fan_speed_layer", "0"},
            {"slow_down_for_layer_cooling", "0"}, {"reduce_fan_stop_start_freq", "1"},
            {"z_direction_outwall_speed_continuous", "1"}, {"enable_arc_fitting", "0"},
            {"sparse_infill_density", "0%"}, {"top_shell_layers", "1"}, {"bottom_shell_layers", "1"},
            {"brim_type", "no_brim"}, {"skirt_loops", "0"}
        });
        // This project-only identity is supplied by the preset bundle in the app,
        // and is required by full-print filament time estimation.
        config.set_deserialize_strict("filament_self_index", "1");
        config.set_key_value("wave_overhang_flow_ratio", new ConfigOptionFloat(flow_ratio));
        TriangleMesh stepped = make_cube(8, 12, 0.8);
        TriangleMesh shelf = make_cube(20, 12, 0.8);
        shelf.translate(0.f, 0.f, 0.8f);
        stepped.merge(shelf);
        Model model;
        auto *object = model.add_object();
        object->name = "wave-overhang-regression.stl";
        object->add_volume(std::move(stepped));
        object->add_instance();
        object->ensure_on_bed();
        Print print;
        print.set_status_silent();
        print.apply(model, config);
        print.process();
        const auto path = boost::filesystem::temp_directory_path() / boost::filesystem::unique_path("wave-overhang-%%%%-%%%%.gcode");
        struct RemoveFile {
            boost::filesystem::path path;
            ~RemoveFile() { boost::system::error_code ec; boost::filesystem::remove(path, ec); }
        } cleanup{path};
        GCodeProcessorResult result;
        print.export_gcode(path.string(), &result, nullptr);
        std::ifstream stream(path.string());
        const std::string gcode((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
        REQUIRE_FALSE(gcode.empty());
        CHECK(gcode.find("_WAVE_FAN_") == std::string::npos);
        const auto flavor = config.opt_enum<GCodeFlavor>("gcode_flavor");
        std::string wave_command = GCodeWriter::set_fan(flavor, 90);
        std::string baseline_command = GCodeWriter::set_fan(flavor, 20);
        wave_command.erase(wave_command.find_last_not_of("\r\n") + 1);
        baseline_command.erase(baseline_command.find_last_not_of("\r\n") + 1);
        Metrics metrics;
        bool wave_fan = false;
        bool saw_wave_fan = false;
        GCodeReader reader;
        reader.apply_config(config);
        reader.parse_buffer(gcode, [&](GCodeReader &state, const GCodeReader::GCodeLine &line) {
            if (line.raw() == wave_command) {
                wave_fan = true;
                saw_wave_fan = true;
            } else if (line.raw() == baseline_command) {
                if (wave_fan)
                    metrics.restored_fan = true;
                wave_fan = false;
            }
            const float feedrate = line.new_F(state);
            if (wave_fan && line.extruding(state) && line.dist_XY(state) > 0) {
                ++metrics.wave_moves;
                metrics.wave_extrusion += line.dist_E(state);
                CHECK(feedrate == Approx(7.f * 60.f).margin(0.1));
            }
            if (line.travel() && line.dist_XY(state) > 0) {
                if (feedrate == Approx(13.f * 60.f).margin(0.1))
                    metrics.wave_travel = true;
                if (metrics.wave_travel && feedrate == Approx(150.f * 60.f).margin(0.1))
                    metrics.restored_travel = true;
            }
        });
        CHECK(saw_wave_fan);
        return metrics;
    };
    const Metrics baseline = export_metrics(1.);
    const Metrics increased = export_metrics(1.3);
    REQUIRE(baseline.wave_moves > 0);
    CHECK(increased.wave_moves == baseline.wave_moves);
    CHECK(baseline.wave_travel);
    CHECK(baseline.restored_travel);
    CHECK(baseline.restored_fan);
    // Shell paths share speed/cooling, but only unsupported wave material gets extra flow.
    CHECK(increased.wave_extrusion > baseline.wave_extrusion * 1.02);
    CHECK(increased.wave_extrusion < baseline.wave_extrusion * 1.29);
}
