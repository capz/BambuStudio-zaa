#include <catch2/catch.hpp>

#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/TriangleMesh.hpp"

using namespace Slic3r;

namespace {

struct FinsValidationPrint {
    Model model;
    Print print;
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    ModelObject *post;

    FinsValidationPrint()
    {
        config.set_key_value("print_sequence", new ConfigOptionEnum<PrintSequence>(PrintSequence::ByObject));
        config.set_key_value("enable_support", new ConfigOptionBool(true));
        config.set_key_value("support_type", new ConfigOptionEnum<SupportType>(stFinsAuto));
        config.set_key_value("support_sway_braces", new ConfigOptionBool(true));
        config.set_key_value("enforce_support_layers", new ConfigOptionInt(0));
        config.set_key_value("raft_layers", new ConfigOptionInt(0));
        config.set_key_value("layer_height", new ConfigOptionFloat(0.2));
        config.set_key_value("initial_layer_print_height", new ConfigOptionFloat(0.2));
        config.set_key_value("filament_map_mode", new ConfigOptionEnum<FilamentMapMode>(fmmManual));
        config.set_key_value("enable_prime_tower", new ConfigOptionBool(false));
        config.set_key_value("enable_wrapping_detection", new ConfigOptionBool(false));
        config.set_key_value("curr_bed_type", new ConfigOptionEnum<BedType>(btPTE));
        config.set_key_value("textured_plate_temp", new ConfigOptionInts{55});

        post = model.add_object();
        post->name = "sway-brace-post";
        post->add_volume(make_cube(10., 10., 90.));
        post->add_instance()->set_offset(Vec3d(60., 60., 0.));
        post->ensure_on_bed();
        print.set_status_silent();
    }

    void apply()
    {
        print.apply(model, config);
        REQUIRE(print.objects().size() == 1);
        REQUIRE(print.objects().front()->instances().size() == post->instances.size());
    }

    StringObjectException validate() const
    {
        std::vector<StringObjectException> warnings;
        return print.validate(&warnings);
    }
};

} // namespace

TEST_CASE("Sway braces reject by-object printing before support generation", "[fins-validation]")
{
    FinsValidationPrint fixture;

    SECTION("A single print object is checked")
    {
        fixture.apply();
    }

    SECTION("Duplicate instances sharing one print object are checked")
    {
        fixture.post->add_instance()->set_offset(Vec3d(60., 140., 0.));
        fixture.post->ensure_on_bed();
        fixture.apply();
        REQUIRE(fixture.print.objects().front()->instances().size() == 2);
    }

    SECTION("Per-object support overrides are checked")
    {
        fixture.config.set_key_value("enable_support", new ConfigOptionBool(false));
        fixture.config.set_key_value("support_type", new ConfigOptionEnum<SupportType>(stNormalAuto));
        fixture.config.set_key_value("support_sway_braces", new ConfigOptionBool(false));
        fixture.post->config.set_key_value("enable_support", new ConfigOptionBool(true));
        fixture.post->config.set_key_value("support_type", new ConfigOptionEnum<SupportType>(stFinsAuto));
        fixture.post->config.set_key_value("support_sway_braces", new ConfigOptionBool(true));
        fixture.apply();
    }

    const StringObjectException error = fixture.validate();
    CAPTURE(error.string);
    REQUIRE_FALSE(error.string.empty());
    REQUIRE(error.opt_key == "support_sway_braces");
    REQUIRE(error.object == fixture.print.objects().front());
    REQUIRE_FALSE(error.is_warning);
}

TEST_CASE("Sway-brace validation preserves supported configurations", "[fins-validation]")
{
    FinsValidationPrint fixture;

    SECTION("Fins and sway braces are allowed by layer")
    {
        fixture.config.set_key_value("print_sequence", new ConfigOptionEnum<PrintSequence>(PrintSequence::ByLayer));
    }

    SECTION("Fins without sway braces are allowed by object")
    {
        fixture.config.set_key_value("support_sway_braces", new ConfigOptionBool(false));
    }

    SECTION("A stored sway-brace flag does not block normal supports")
    {
        fixture.config.set_key_value("support_type", new ConfigOptionEnum<SupportType>(stNormalAuto));
    }

    SECTION("A stored sway-brace flag does not block tree supports")
    {
        fixture.config.set_key_value("support_type", new ConfigOptionEnum<SupportType>(stTreeAuto));
    }

    SECTION("A stored sway-brace flag does not block inactive supports")
    {
        fixture.config.set_key_value("enable_support", new ConfigOptionBool(false));
    }

    SECTION("Enforced support alone does not activate sway braces")
    {
        fixture.config.set_key_value("enable_support", new ConfigOptionBool(false));
        fixture.config.set_key_value("enforce_support_layers", new ConfigOptionInt(2));
    }

    SECTION("An object can disable globally enabled sway braces")
    {
        fixture.post->config.set_key_value("support_sway_braces", new ConfigOptionBool(false));
    }

    fixture.apply();
    if (fixture.config.opt_int("enforce_support_layers") > 0) {
        REQUIRE(fixture.print.objects().front()->has_support());
        REQUIRE_FALSE(fixture.print.objects().front()->config().enable_support.value);
    }
    const StringObjectException error = fixture.validate();
    CAPTURE(error.string);
    REQUIRE(error.string.empty());
}

TEST_CASE("Changing print sequence updates sway-brace validation", "[fins-validation]")
{
    FinsValidationPrint fixture;
    fixture.config.set_key_value("print_sequence", new ConfigOptionEnum<PrintSequence>(PrintSequence::ByLayer));
    fixture.apply();
    REQUIRE(fixture.validate().string.empty());

    fixture.config.set_key_value("print_sequence", new ConfigOptionEnum<PrintSequence>(PrintSequence::ByObject));
    fixture.apply();
    REQUIRE(fixture.validate().opt_key == "support_sway_braces");

    fixture.config.set_key_value("print_sequence", new ConfigOptionEnum<PrintSequence>(PrintSequence::ByLayer));
    fixture.apply();
    REQUIRE(fixture.validate().string.empty());
}
