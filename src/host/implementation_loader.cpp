#include "hakoniwa/sensor_adapter/host/implementation_loader.hpp"

#include <cctype>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <set>
#include <type_traits>

#include <nlohmann/json.hpp>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace hakoniwa::sensor_adapter::host {

namespace {

// A shared library, opened so that its names do not join those of the program.
class Library {
public:
    bool open(const std::string& path, std::string& error)
    {
#if defined(_WIN32)
        handle_ = LoadLibraryA(path.c_str());
        if (handle_ == nullptr) {
            error = "Windows error " + std::to_string(GetLastError());
        }
#else
        handle_ = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (handle_ == nullptr) {
            const char* reason = dlerror();
            error = reason != nullptr ? reason : "unknown error";
        }
#endif
        return handle_ != nullptr;
    }

    template <class Function>
    Function find(const std::string& symbol) const
    {
#if defined(_WIN32)
        return reinterpret_cast<Function>(GetProcAddress(handle_, symbol.c_str()));
#else
        return reinterpret_cast<Function>(dlsym(handle_, symbol.c_str()));
#endif
    }

    void close()
    {
#if defined(_WIN32)
        FreeLibrary(handle_);
#else
        dlclose(handle_);
#endif
        handle_ = nullptr;
    }

private:
#if defined(_WIN32)
    HMODULE handle_{nullptr};
#else
    void* handle_{nullptr};
#endif
};

bool is_name(const std::string& name)
{
    if (name.empty() || std::isdigit(static_cast<unsigned char>(name[0]))) {
        return false;
    }
    for (const char c : name) {
        if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_') {
            return false;
        }
    }
    return true;
}

// Checks one descriptor: every kind has a version and a name.
template <class Descriptor>
bool check_descriptor(const char* what, const Descriptor* descriptor, std::uint32_t version, const std::string& name,
                      std::string& error)
{
    if (descriptor == nullptr) {
        error = std::string(what) + " is nullptr";
        return false;
    }
    if constexpr (std::is_same_v<Descriptor, SensorAdapterImplementation>) {
        if (!supports_implementation_version(descriptor->version)) {
            error = std::string(what) + " has version " + std::to_string(descriptor->version) +
                    ", this host supports versions 1 to " + std::to_string(kSensorAdapterImplementationVersion);
            return false;
        }
    } else if (descriptor->version != version) {
        error = std::string(what) + " has version " + std::to_string(descriptor->version) + ", this host needs " +
                std::to_string(version);
        return false;
    }
    if (descriptor->name == nullptr || name != descriptor->name) {
        error = std::string(what) + " is named " + (descriptor->name != nullptr ? descriptor->name : "(none)");
        return false;
    }
    return true;
}

bool check_implementation(const LoadedImplementation& implementation, const std::string& name, std::string& error)
{
    if (!check_descriptor("the table of sensors", implementation.adapters, kSensorAdapterImplementationVersion, name,
                          error)) {
        return false;
    }
    if (implementation.ray_caster != nullptr) {
        if (!check_descriptor("the ray caster", implementation.ray_caster, kRayCasterProviderVersion, name, error)) {
            return false;
        }
        if (implementation.ray_caster->create_world == nullptr) {
            error = "the ray caster has no create_world";
            return false;
        }
    }
    if (implementation.host_model != nullptr &&
        !check_descriptor("the host model", implementation.host_model, kHostModelImplementationVersion, name, error)) {
        return false;
    }
    if (implementation.state != nullptr) {
        if (!check_descriptor("the state provider", implementation.state, kSensorStateProviderVersion, name, error)) {
            return false;
        }
        if (implementation.state->find == nullptr) {
            error = "the state provider has no find";
            return false;
        }
    }
    return true;
}

// Takes the descriptor of an entry point. An entry point the library lacks leaves it nullptr;
// one that returns nullptr is an error.
template <class Descriptor>
bool take(const Library& library, const std::string& symbol, const Descriptor*& descriptor, std::string& error)
{
    const auto entry = library.find<const Descriptor* (*)()>(symbol);
    if (entry == nullptr) {
        return true;
    }
    descriptor = entry();
    if (descriptor == nullptr) {
        error = symbol + "() returned nullptr";
        return false;
    }
    return true;
}

bool read_library(const Library& library, const std::string& name, LoadedImplementation& out, std::string& error)
{
    const std::string table = "hako_sensor_adapter_implementation_" + name;
    const std::string abi = "hako_sensor_adapter_abi_" + name;
    if (library.find<void (*)()>(table) == nullptr) {
        error = "it has no " + table + "()";
        return false;
    }
    // Plain C first: no C++ type is touched before the two sides are known to agree on them.
    const auto abi_entry = library.find<const char* (*)()>(abi);
    if (abi_entry == nullptr) {
        error = "it has no " + abi + "(), so its compiler settings are unknown; build it with the current " +
                "sensor_adapter_implementation.hpp and show that name too";
        return false;
    }
    const char* built = abi_entry();
    if (built == nullptr || std::strcmp(built, HAKO_SENSOR_ADAPTER_ABI) != 0) {
        error = std::string("it was built with ") + (built != nullptr ? built : "(unknown)") + ", this host with " +
                HAKO_SENSOR_ADAPTER_ABI;
        return false;
    }
    return take(library, table, out.adapters, error) &&
           take(library, "hako_ray_caster_provider_" + name, out.ray_caster, error) &&
           take(library, "hako_sensor_host_model_" + name, out.host_model, error) &&
           take(library, "hako_sensor_state_provider_" + name, out.state, error) &&
           check_implementation(out, name, error);
}

}  // namespace

bool ImplementationLoader::add_linked(const LoadedImplementation& implementation, std::string& error)
{
    const char* given = implementation.adapters != nullptr ? implementation.adapters->name : nullptr;
    const std::string name = given != nullptr ? given : "";
    if (!is_name(name)) {
        error = "a linked implementation has no valid name";
        return false;
    }
    std::string reason;
    if (!check_implementation(implementation, name, reason)) {
        error = "implementation " + name + ": " + reason;
        return false;
    }
    if (!entries_.emplace(name, Entry{"", true, implementation}).second) {
        error = "implementation " + name + " is registered twice";
        return false;
    }
    return true;
}

bool ImplementationLoader::add_library(const std::string& name, const std::string& path, std::string& error)
{
    if (!is_name(name)) {
        error = "\"" + name + "\" is not a valid implementation name";
        return false;
    }
    if (path.empty()) {
        error = "implementation " + name + ": the path of its library is empty";
        return false;
    }
    if (!entries_.emplace(name, Entry{path, false, {}}).second) {
        error = "implementation " + name + " is registered twice";
        return false;
    }
    return true;
}

bool ImplementationLoader::add_config(const std::string& config_path, std::string& error)
{
    std::ifstream in(config_path);
    if (!in) {
        error = "cannot open " + config_path;
        return false;
    }
    // The parser keeps only the last value for a repeated key.
    std::set<std::string> names;
    std::optional<std::string> duplicate;
    bool implementations = false;
    const auto check_keys = [&](int depth, nlohmann::json::parse_event_t event, const nlohmann::json& key) {
        if (event == nlohmann::json::parse_event_t::key) {
            if (depth == 1) {
                implementations = key == "implementations";
                names.clear();
            } else if (depth == 2 && implementations && !duplicate) {
                const auto& name = key.get_ref<const std::string&>();
                if (!names.insert(name).second) {
                    duplicate = name;
                }
            }
        }
        return true;
    };
    const auto config = nlohmann::json::parse(in, check_keys, false);
    if (!config.is_object()) {
        error = config_path + " is not a JSON object";
        return false;
    }
    if (duplicate) {
        error = config_path + ": implementation " + *duplicate + " is registered twice";
        return false;
    }
    const auto found = config.find("implementations");
    if (found == config.end()) {
        return true;
    }
    if (!found->is_object()) {
        error = config_path + ": \"implementations\" is not an object of names and library paths";
        return false;
    }
    const auto folder = std::filesystem::absolute(config_path).parent_path();
    for (const auto& [name, library] : found->items()) {
        if (!library.is_string() || library.get_ref<const std::string&>().empty()) {
            error = config_path + ": implementations." + name + " is not the path of a library";
            return false;
        }
        // An absolute path replaces the folder.
        const auto path = (folder / library.get<std::string>()).lexically_normal().string();
        if (!add_library(name, path, error)) {
            error = config_path + ": " + error;
            return false;
        }
    }
    return true;
}

const LoadedImplementation* ImplementationLoader::find(const std::string& name, std::string& error)
{
    const auto found = entries_.find(name);
    if (found == entries_.end()) {
        std::string known;
        for (const auto& entry : entries_) {
            known += (known.empty() ? "" : ", ") + entry.first;
        }
        error = "implementation " + name + " is not registered (registered: " + (known.empty() ? "none" : known) + ")";
        return nullptr;
    }
    Entry& entry = found->second;
    if (!entry.loaded) {
        Library library;
        std::string reason;
        if (!library.open(entry.path, reason)) {
            error = "implementation " + name + ": cannot open " + entry.path + ": " + reason;
            return nullptr;
        }
        LoadedImplementation implementation;
        if (!read_library(library, name, implementation, reason)) {
            library.close();
            error = "implementation " + name + ": " + entry.path + ": " + reason;
            return nullptr;
        }
        entry.implementation = implementation;
        entry.loaded = true;
    }
    return &entry.implementation;
}

bool ImplementationLoader::load_all(std::vector<LoadedImplementation>& out, std::string& error)
{
    std::vector<LoadedImplementation> loaded;
    loaded.reserve(entries_.size());
    for (const auto& entry : entries_) {
        const auto* implementation = find(entry.first, error);
        if (implementation == nullptr) {
            return false;
        }
        loaded.push_back(*implementation);
    }
    out.swap(loaded);
    return true;
}

}  // namespace hakoniwa::sensor_adapter::host
