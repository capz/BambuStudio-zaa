#include <catch2/catch.hpp>

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/TriangleMesh.hpp"

using namespace Slic3r;

namespace {

// Exercise the support generators independently of the wave algorithm: the
// supplied coverage represents a successfully printed shelf on its first layer.
size_t shelf_support_layers(SupportType type, SupportMaterialStyle style,
                            bool completed_wave, bool skip_wave_support, bool enforcer,
                            bool use_preview = false, bool enable_waves = false, int wall_count = 3,
                            bool disable_waves_after_preview = false)
{
    Model model;
    ModelObject *model_object = model.add_object();
    model_object->name = "Wave support shelf";
    model_object->add_volume(make_cube(10., 20., 3.), ModelVolumeType::MODEL_PART, false);
    TriangleMesh shelf = make_cube(30., 20., 1.);
    shelf.translate(0., 0., 3.);
    model_object->add_volume(std::move(shelf), ModelVolumeType::MODEL_PART, false);
    if (enforcer) {
        TriangleMesh enforced = make_cube(8., 12., 1.);
        enforced.translate(12., 4., 2.8);
        model_object->add_volume(std::move(enforced), ModelVolumeType::SUPPORT_ENFORCER, false);
    }
    model_object->add_instance();

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        {"layer_height", "0.2"}, {"initial_layer_print_height", "0.2"},
        {"enable_support", "1"}, {"bridge_no_support", "0"},
        {"support_remove_small_overhang", "0"}, {"support_critical_regions_only", "0"},
        {"support_on_build_plate_only", "0"}, {"support_top_z_distance", "0.2"},
        {"support_remaining_areas_after_wave_overhangs", (use_preview ? skip_wave_support : !skip_wave_support) ? "1" : "0"}
    });
    config.set_key_value("wave_overhangs", new ConfigOptionBool(use_preview ? enable_waves : true));
    config.set_key_value("wall_loops", new ConfigOptionInt(wall_count));
    config.set_key_value("support_type", new ConfigOptionEnum<SupportType>(type));
    config.set_key_value("support_style", new ConfigOptionEnum<SupportMaterialStyle>(style));

    Print print;
    print.set_status_silent();
    print.auto_assign_extruders(model_object);
    print.apply(model, config);
    REQUIRE(print.objects().size() == 1);
    PrintObject *object = print.get_object(0);
    object->slice();
    REQUIRE(object->layer_count() > 2);
    if (!use_preview) {
        // Establish valid walls through the public lifecycle before supplying
        // controlled successful coverage. Changing only the exclusion option
        // invalidates support while leaving those walls cached.
        object->generate_support_preview();
        REQUIRE(object->is_step_done(posPerimeters));
        config.set_key_value("support_remaining_areas_after_wave_overhangs", new ConfigOptionBool(skip_wave_support));
        print.apply(model, config);
        object = print.get_object(0);
        REQUIRE(object->is_step_done(posPerimeters));
        for (Layer *layer : object->layers())
            for (LayerRegion *region : layer->regions())
                region->set_wave_overhang_filled_area({});
    }
    if (completed_wave) {
        bool shelf_covered = false;
        for (size_t layer_id = 1; layer_id < object->layer_count(); ++layer_id) {
            Layer *layer = object->get_layer(int(layer_id));
            // Identify the shelf by its newly unsupported area, avoiding reliance
            // on absolute coordinates after the slicer's object-centering step.
            if (diff(layer->lslices, layer->lower_layer->lslices).empty())
                continue;
            REQUIRE_FALSE(layer->regions().empty());
            layer->get_region(0)->set_wave_overhang_filled_area(to_polygons(layer->lslices));
            shelf_covered = true;
        }
        REQUIRE(shelf_covered);
    }
    if (use_preview) {
        object->generate_support_preview();
        CHECK(object->is_step_done(posPerimeters) == (enable_waves && wall_count > 0));
        if (enable_waves && wall_count > 0) {
            bool has_successful_waves = false;
            for (const Layer *layer : object->layers())
                has_successful_waves |= !layer->wave_overhang_filled_area().empty();
            CHECK(has_successful_waves);
        }
    } else
        object->generate_support_preview();
    if (disable_waves_after_preview) {
        REQUIRE(use_preview);
        REQUIRE(enable_waves);
        PrintObject *original_object = object;
        config.set_key_value("wave_overhangs", new ConfigOptionBool(false));
        print.apply(model, config);
        object = print.get_object(0);
        REQUIRE(object == original_object);
        REQUIRE_FALSE(object->is_step_done(posPerimeters));
        // Disabled regions must stop suppressing support immediately, even
        // before the slice-only preview discards their old cached coverage.
        for (const Layer *layer : object->layers())
            CHECK(layer->wave_overhang_filled_area().empty());
        object->generate_support_preview();
        CHECK_FALSE(object->is_step_done(posPerimeters));
        for (const Layer *layer : object->layers())
            for (const LayerRegion *region : layer->regions())
                CHECK(region->wave_overhang_filled_area().empty());
    }
    size_t nonempty_support_layers = 0;
    for (const SupportLayer *layer : object->support_layers())
        if (!layer->support_fills.entities.empty())
            ++nonempty_support_layers;
    return nonempty_support_layers;
}

TEST_CASE("Support painting previews build walls only for enabled wave material", "[WaveOverhangs][Support]")
{
    SECTION("Ordinary profiles retain the slice-only preview") {
        shelf_support_layers(stNormalAuto, smsGrid, false, true, false, true, false, 3);
    }
    SECTION("Enabled waves populate coverage before support is generated") {
        shelf_support_layers(stNormalAuto, smsGrid, false, true, false, true, true, 3);
    }
    SECTION("Zero-wall profiles retain the slice-only preview") {
        shelf_support_layers(stNormalAuto, smsGrid, false, true, false, true, true, 0);
    }
    SECTION("Turning waves off restores support on the same cached print object") {
        CHECK(shelf_support_layers(stNormalAuto, smsGrid, false, true, false, true, true, 3, true) > 0);
    }
}

} // namespace

TEST_CASE("Successful wave coverage suppresses automatic support across support styles", "[WaveOverhangs][Support]")
{
    const int variant = GENERATE(0, 1, 2);
    const SupportType type = variant == 0 ? stNormalAuto : stTreeAuto;
    const SupportMaterialStyle style = variant == 0 ? smsGrid : variant == 1 ? smsTreeSlim : smsTreeOrganic;
    INFO("support style=" << variant);
    SECTION("Unfilled shelves retain automatic fallback support") {
        CHECK(shelf_support_layers(type, style, false, true, false) > 0);
    }
    SECTION("Successfully filled shelves omit automatic support") {
        CHECK(shelf_support_layers(type, style, true, true, false) == 0);
    }
    SECTION("The support exclusion switch can restore support") {
        CHECK(shelf_support_layers(type, style, true, false, false) > 0);
    }
    SECTION("Explicit enforcers still support a successfully filled shelf") {
        CHECK(shelf_support_layers(type, style, true, true, true) > 0);
    }
}
