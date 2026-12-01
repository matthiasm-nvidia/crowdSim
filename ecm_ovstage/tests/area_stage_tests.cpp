// CPU tests through the real USD population API, including Blender custom properties.
#include <ecm_ovstage/StageData.h>
#include <ecm_ovstage/StageMesh.h>
#include <cmath>
#include <cstdio>
#include <map>
#include <stdexcept>
#include <string>

namespace
{
namespace stage = ecm_ovstage::stage;
int failures = 0;
void expect(bool condition, const char *message)
{
    if (!condition)
    {
        std::printf("FAILED: %s\n", message);
        ++failures;
    }
}

struct Runtime
{
    Runtime()
    {
        const ovstage_config_entry_t entries[] = {
            ovstage_config_entry_binary_package_root_path(stage::str(ECM_TEST_OVSTAGE_BIN))};
        const ovstage_config_t config{entries, 1};
        stage::check(ovstage_initialize(&config));
    }
    ~Runtime() { ovstage_shutdown(); }
};

struct Stage
{
    ovstage_instance_t *handle = nullptr;
    Stage()
    {
        ovstage_instance_desc_t desc{};
        desc.name = "ecm-area-test";
        stage::check(ovstage_create_instance(&desc, &handle));
    }
    ~Stage() { ovstage_destroy_instance(handle); }
    ecm_ovstage::StageTriangles extract(const std::string &text)
    {
        const ovx_string_t properties[] = {stage::str("areaNr"), stage::str("userProperties:areaNr")};
        const ovx_string_t primMetadata[] = {stage::str("instanceable")};
        const ovx_string_t metadata[] = {stage::str("upAxis"), stage::str("metersPerUnit")};
        ovstage_population_selector_t selector{};
        selector.prim_predicate.kind = OVSTAGE_POPULATION_PRIM_PREDICATE_ALL;
        selector.property_predicate = ovstage_population_property_predicate_has_name(properties, 2);
        selector.prim_metadata_paths = primMetadata;
        selector.prim_metadata_path_count = 1;
        ovstage_population_desc_t desc{};
        desc.domains = OVSTAGE_POPULATION_DOMAIN_RENDERING;
        desc.selectors = &selector;
        desc.selector_count = 1;
        desc.stage_metadata_paths = metadata;
        desc.stage_metadata_path_count = 2;
        stage::populationWait(handle, ovstage_population_open_usd_from_string_with_desc(
                                          handle, {text.data(), text.size()}, 1, 0, &desc, 1));
        stage::seal(handle, 1);
        stage::wait(handle, ovstage_compute_hierarchy(handle, OVSTAGE_HIERARCHY_COMPUTATION_MODEL_DEFAULT_CPU, 1, 2));
        stage::seal(handle, 2);
        return ecm_ovstage::extractStageTriangles(handle, 2, "/__Viewer");
    }
};

std::string mesh(const std::string &name, const std::string &properties = {})
{
    return "def Mesh \"" + name + "\" {\n"
           "point3f[] points = [(0,0,0), (1,0,0), (1,1,0), (0,1,0)]\n"
           "int[] faceVertexCounts = [4]\nint[] faceVertexIndices = [0,1,2,3]\n" + properties + "\n}\n";
}
const std::string header = "#usda 1.0\n(\nupAxis = \"Z\"\nmetersPerUnit = 1\n)\n";

void markers()
{
    Stage test;
    const auto source = header + mesh("Floor") + mesh("Direct", "custom int areaNr = 0") +
        "def Xform \"Group\" {\ncustom int userProperties:areaNr = 1\n"
        "token visibility = \"invisible\"\nuniform token purpose = \"guide\"\n"
        "double3 xformOp:translate = (10,20,3)\nuniform token[] xformOpOrder = [\"xformOp:translate\"]\n" +
        mesh("Inherited") + "def Xform \"Override\" {\ncustom int areaNr = 2\n"
        "custom int userProperties:areaNr = 99\n" + mesh("Local") + "}\n}\n" +
        mesh("HiddenPhysical", "token visibility = \"invisible\"") +
        "class Xform \"Model\" {\n" + mesh("InstancedMesh") + "}\n"
        "def Xform \"Instance\" (\nreferences = </Model>\ninstanceable = true\n) {\ncustom int areaNr = 7\n"
        "double3 xformOp:translate = (30,0,0)\nuniform token[] xformOpOrder = [\"xformOp:translate\"]\n}\n"
        "def Xform \"PhysicalInstance\" (\nreferences = </Model>\ninstanceable = true\n) {\n"
        "double3 xformOp:translate = (40,0,0)\nuniform token[] xformOpOrder = [\"xformOp:translate\"]\n}\n"
        "class Xform \"MarkedModel\" {\n" + mesh("MarkedChild", "custom int userProperties:areaNr = 8") + "}\n"
        "def Xform \"PrototypeMarkedInstance\" (\nreferences = </MarkedModel>\ninstanceable = true\n) {\n"
        "double3 xformOp:translate = (50,0,0)\nuniform token[] xformOpOrder = [\"xformOp:translate\"]\n}\n"
        "class Xform \"RootMarkedModel\" {\ncustom int areaNr = 9\n" + mesh("Child") + "}\n"
        "def Xform \"RootOverride\" (\nreferences = </RootMarkedModel>\ninstanceable = true\n) {\n"
        "custom int areaNr = 10\n}\n";
    const auto extracted = test.extract(source);
    expect(extracted.mesh.indices.size() == 12, "only floor and unmarked instance are physical; no prototype duplicates");
    expect(extracted.areas.size() == 6, "all direct, inherited and instanced markers are extracted");
    expect(extracted.zUp && std::abs(extracted.metersPerUnit - 1) < 1e-9, "stage units retained");
    bool physicalInstance = false;
    for (const auto &p : extracted.mesh.vertices)
        physicalInstance |= std::abs(p.x - 40) < 1e-9;
    expect(physicalInstance, "physical native instance world placement retained");
    std::map<int32_t, const ecm::Area *> areas;
    for (const auto &area : extracted.areas)
        areas[area.number] = &area;
    expect(areas.count(0) == 1, "zero is a valid area number");
    expect(areas.count(1) == 1, "Blender property inherited from hidden guide parent");
    expect(areas.count(2) == 1 && !areas.count(99), "nearest ancestor and plain alias take precedence");
    if (areas.count(1))
    {
        const auto &p = areas.at(1)->mesh.vertices.front();
        expect(std::abs(p.x - 10) < 1e-9 && std::abs(p.y - 20) < 1e-9 && std::abs(p.z - 3) < 1e-9,
               "marker world transform retained");
    }
    expect(areas.count(7) == 1, "native instance root area reaches mesh");
    if (areas.count(7))
        expect(std::abs(areas.at(7)->mesh.vertices.front().x - 30) < 1e-9, "native marker placement retained");
    expect(areas.count(8) == 1, "prototype-child area reaches mesh");
    if (areas.count(8))
        expect(std::abs(areas.at(8)->mesh.vertices.front().x - 50) < 1e-9, "prototype marker placement retained");
    expect(areas.count(10) == 1 && !areas.count(9), "instance root opinion overrides referenced model root");
}

void invalidMarker()
{
    Stage test;
    bool rejected = false;
    try
    {
        test.extract(header + mesh("Invalid", "custom double areaNr = 1.5"));
    }
    catch (const std::runtime_error &e)
    {
        rejected = std::string(e.what()).find("areaNr must be") != std::string::npos;
    }
    expect(rejected, "fractional area number rejected clearly");
}
} // namespace

int main()
{
    try
    {
        Runtime runtime;
        markers();
        invalidMarker();
    }
    catch (const std::exception &e)
    {
        std::printf("ERROR: %s\n", e.what());
        return 1;
    }
    std::printf("Area stage tests: %d failure(s)\n", failures);
    return failures ? 1 : 0;
}
