// The loader finds implementations by name: linked into the host, or in shared libraries opened
// when first asked for (docs/spec/implementation-loader.md).
#include "hakoniwa/sensor_adapter/host/implementation_loader.hpp"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace sa = hakoniwa::sensor_adapter;
using sa::host::ImplementationLoader;
using sa::host::LoadedImplementation;

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(in_program);

namespace {

int failures = 0;

void check(bool condition, const std::string& what)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", what.c_str());
        ++failures;
    }
}

void refused(bool accepted, const std::string& error, const std::string& expected)
{
    check(!accepted, "refused: " + expected);
    check(error.find(expected) != std::string::npos, "the error \"" + error + "\" tells \"" + expected + "\"");
}

std::string library(const std::string& name)
{
    return std::string("loader/loader_") + name + LOADER_TEST_SUFFIX;
}

std::string write(const std::string& file, const std::string& text)
{
    const std::string path = std::string(LOADER_TEST_DIR) + "/" + file;
    std::ofstream(path) << text;
    return path;
}

double answer(const LoadedImplementation& implementation)
{
    std::string error;
    const auto sensor = implementation.adapters->create_joint(sa::JointSensorAdapterSetup{}, error);
    sa::JointSensorSample out{};
    sensor->step(sa::JointSensorTruth{}, out, error);
    return out.position;
}

// IML-010, IML-020, IML-030, IML-060, IML-120: one implementation in the program and two libraries,
// all with classes of the same names.
void two_libraries()
{
    const auto config = write("loader_two.json", "{\"other\": 1, \"implementations\": {\"first\": \"" +
                              library("first") + "\", \"second\": \"" + library("second") + "\"}}");
    std::string error;
    const LoadedImplementation* first = nullptr;
    const LoadedImplementation* second = nullptr;
    {
        ImplementationLoader loader;
        check(loader.add_linked({HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(in_program)(), nullptr, nullptr}, error),
              "in_program " + error);
        check(loader.add_config(config, error), "config " + error);
        const auto* program = loader.find("in_program", error);
        check(program != nullptr && answer(*program) == 3.0, "the program's own class");
        first = loader.find("first", error);
        check(first != nullptr, "first " + error);
        second = loader.find("second", error);
        check(second != nullptr, "second " + error);
        if (first == nullptr || second == nullptr) {
            return;
        }
        check(loader.find("first", error) == first, "asked twice, the same");
        check(answer(*first) == 1.0 && answer(*second) == 2.0 && answer(*first) == 1.0, "each its own class");
        check(program != nullptr && answer(*program) == 3.0, "the program's own class again");
        check(sa::provided_sensor_types(*first->adapters) == std::vector<std::string>{"joint"}, "types");
        check(first->ray_caster == nullptr && first->host_model == nullptr, "first has sensors only");
        check(second->ray_caster != nullptr && second->host_model != nullptr, "second has all three");
    }
    // IML-070: the libraries stay open.
    ImplementationLoader loader;
    check(loader.add_config(config, error), "config again");
    second = loader.find("second", error);
    check(second != nullptr && answer(*second) == 2.0, "opened again");
}

// IML-055, IML-070: the copies work after the loader is gone.
void load_all()
{
    std::string error;
    std::vector<LoadedImplementation> all;
    {
        ImplementationLoader loader;
        const auto config = write("loader_all.json", "{\"implementations\": {\"second\": \"" +
                                  library("second") + "\", \"first\": \"" + library("first") + "\"}}");
        check(loader.add_linked({HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(in_program)(), nullptr, nullptr}, error),
              "in_program " + error);
        check(loader.add_config(config, error), "config " + error);
        const auto* first = loader.find("first", error);
        check(first != nullptr, "first " + error);
        check(loader.load_all(all, error), "load all " + error);
        check(all.size() == 3, "all three implementations");
        if (first == nullptr || all.size() != 3) {
            return;
        }
        check(all[0].adapters == first->adapters, "already loaded first");
    }
    check(answer(all[0]) == 1.0 && answer(all[1]) == 3.0 && answer(all[2]) == 2.0, "all in name order");
    check(all[2].ray_caster != nullptr && all[2].host_model != nullptr, "second has all three descriptors");

    ImplementationLoader loader;
    check(loader.add_linked(all[1], error), "linked again");
    check(loader.add_library("missing", std::string(LOADER_TEST_DIR) + "/no_such_library", error), "missing");
    std::string expected;
    refused(loader.find("missing", expected) != nullptr, expected, "cannot open");
    refused(loader.load_all(all, error), error, "cannot open");
    check(error == expected, "same error as find");
    check(all.size() == 3 && answer(all[0]) == 1.0 && answer(all[1]) == 3.0 && answer(all[2]) == 2.0,
          "failure leaves all unchanged");

    ImplementationLoader empty;
    check(empty.load_all(all, error) && all.empty(), "empty loader clears the output");
}

// IML-130: an old table ends at the joint factory.
void version_one()
{
    ImplementationLoader loader;
    std::string error;
    check(loader.add_library("version_one", std::string(LOADER_TEST_DIR) + "/" + library("version_one"), error),
          "register version_one");
    const auto* found = loader.find("version_one", error);
    check(found != nullptr, "load version_one " + error);
    if (!found) return;
    const auto& table = *found->adapters;
    check(table.version == 1 && table.create_joint && answer(*found) == 1.0, "version 1 joint works");
    check(sa::touch_factory(table) == nullptr, "version 1 has no touch factory");
    check(sa::provided_sensor_types(table) == std::vector<std::string>{"joint"}, "version 1 lists only joint");
}

// IML-030: one call for the linked ones too.
void linked()
{
    static sa::SensorAdapterImplementation table;
    table.name = "linked";
    ImplementationLoader loader;
    std::string error;
    check(loader.add_linked({&table, nullptr, nullptr}, error), "linked " + error);
    const auto* found = loader.find("linked", error);
    check(found != nullptr && found->adapters == &table, "linked is found");
    refused(loader.add_linked({&table, nullptr, nullptr}, error), error, "twice");
    refused(loader.add_library("linked", "x", error), error, "twice");
    static sa::SensorAdapterImplementation old;
    old.name = "old";
    old.version = 0;
    refused(loader.add_linked({&old, nullptr, nullptr}, error), error, "version 0");
    refused(loader.add_linked({}, error), error, "no valid name");
}

// IML-040, IML-045, IML-050: every refusal names the implementation and the reason.
void wrong_libraries()
{
    ImplementationLoader loader;
    std::string error;
    const std::string folder = std::string(LOADER_TEST_DIR) + "/";
    for (const char* name : {"bad_version", "bad_name", "bad_abi", "no_table"}) {
        check(loader.add_library(name, folder + library(name), error), std::string("registered ") + name);
    }
    check(loader.add_library("missing", folder + "no_such_library", error), "a missing file is registered");
    check(loader.add_library("third", folder + library("first"), error), "a wrong library is registered");
    refused(loader.find("bad_version", error) != nullptr, error, "version 999");
    check(error.find("supports versions 1 to " + std::to_string(sa::kSensorAdapterImplementationVersion)) !=
              std::string::npos,
          "the error gives the supported versions");
    refused(loader.find("bad_name", error) != nullptr, error, "named other");
    refused(loader.find("bad_abi", error) != nullptr, error, "built with another library");
    refused(loader.find("no_table", error) != nullptr, error, "returned nullptr");
    refused(loader.find("missing", error) != nullptr, error, "cannot open");
    refused(loader.find("third", error) != nullptr, error, "no hako_sensor_adapter_implementation_third()");
    refused(loader.find("unknown", error) != nullptr, error, "registered: bad_abi, bad_name");
}

// IML-020, IML-025: the configuration file.
void wrong_configs()
{
    ImplementationLoader loader;
    std::string error;
    refused(loader.add_config(std::string(LOADER_TEST_DIR) + "/no_such.json", error), error, "cannot open");
    refused(loader.add_config(write("loader_a.json", "{"), error), error, "not a JSON object");
    refused(loader.add_config(write("loader_b.json", "{\"implementations\": []}"), error), error, "not an object");
    refused(loader.add_config(write("loader_c.json", "{\"implementations\": {\"a\": 1}}"), error), error,
            "implementations.a");
    refused(loader.add_config(write("loader_d.json", "{\"implementations\": {\"a-b\": \"x\"}}"), error), error,
            "not a valid implementation name");
    check(loader.add_config(write("loader_e.json", "{\"sensors\": []}"), error), "no implementations is fine");
    const auto duplicate = write("loader_duplicate.json", R"({"implementations":{"first":"a","first":"b"}})");
    refused(loader.add_config(duplicate, error), error, "implementation first is registered twice");
    check(loader.add_linked({HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(in_program)(), nullptr, nullptr}, error),
          "in_program " + error);
    const auto linked = write("loader_linked.json", R"({"implementations":{"in_program":"a"}})");
    refused(loader.add_config(linked, error), error, "implementation in_program is registered twice");
    const auto broken = write("loader_broken.json", R"({"implementations":{"first":"a","first":"b"})");
    refused(loader.add_config(broken, error), error, "not a JSON object");
    const auto other = write("loader_other.json", R"({"host":{"implementations":{"first":1,"first":2}},)"
                                                 R"("implementations":{"first":"a"},"other":{"first":1,"first":2}})");
    check(loader.add_config(other, error), "only direct implementation names count");
}

}  // namespace

int main()
{
    two_libraries();
    load_all();
    version_one();
    linked();
    wrong_libraries();
    wrong_configs();
    if (failures == 0) {
        std::puts("implementation_loader_test: OK");
    }
    return failures == 0 ? 0 : 1;
}
