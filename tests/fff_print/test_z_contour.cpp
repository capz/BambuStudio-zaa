#include <catch2/catch.hpp>
#include "test_data.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"

#include <sstream>

using namespace Slic3r;

TEST_CASE("Only layers with Z-contoured extrusion use outer/inner", "[ZContour]")
{
    // One island with straight sides below a shallow roof. Both kinds of layers
    // occur in the same object and share the same process profile.
    TriangleMesh mesh = make_cube(20., 16., 3.);
    for (Vec3f& v : mesh.its.vertices)
        if (v.z() > 0.f)
            v.z() += 0.05f * v.x();

    for (const std::string generator : {"classic", "arachne"}) {
        for (const bool enabled : {false, true}) {
            CAPTURE(generator, enabled);
            DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
            config.set_deserialize_strict("wall_generator", generator);
            config.set_deserialize_strict("wall_sequence", "inner wall/outer wall");
            config.set("zaa_enabled", enabled);
            config.set("wall_loops", 3);
            config.set("layer_height", 0.2);

            Model model;
            Print print;
            Test::init_print({mesh}, print, model, config, true);
            std::istringstream input(Test::gcode(print));
            struct LayerResult { std::string first_wall; bool inner = false; bool outer = false; bool xyz_extrusion = false; };
            std::vector<LayerResult> layers;
            std::string line;
            for (; std::getline(input, line); ) {
                if (line.find("; CHANGE_LAYER") == 0)
                    layers.emplace_back();
                if (layers.empty())
                    continue;
                auto& layer = layers.back();
                if (layer.first_wall.empty() && (line == "; FEATURE: Outer wall" || line == "; FEATURE: Inner wall"))
                    layer.first_wall = line;
                layer.inner |= line == "; FEATURE: Inner wall";
                layer.outer |= line == "; FEATURE: Outer wall";
                if (line.find("G1 ") == 0 && line.find(" X") != line.npos && line.find(" Y") != line.npos &&
                    line.find(" Z") != line.npos && line.find(" E") != line.npos)
                    layer.xyz_extrusion = true;
            }
            size_t planar = 0, contoured = 0;
            REQUIRE_FALSE(layers.empty());
            CHECK_FALSE(layers.front().xyz_extrusion);
            for (const auto& layer : layers) {
                if (!layer.inner || !layer.outer)
                    continue;
                if (layer.xyz_extrusion) {
                    CHECK(layer.first_wall == "; FEATURE: Outer wall");
                    ++contoured;
                } else {
                    CHECK(layer.first_wall == "; FEATURE: Inner wall");
                    ++planar;
                }
            }
            CHECK(planar > 0);
            CHECK((contoured > 0) == enabled);
        }
    }
}
