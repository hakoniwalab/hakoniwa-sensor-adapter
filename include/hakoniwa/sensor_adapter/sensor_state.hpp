#pragma once
// Saving and restoring the state of a sensor (docs/spec/sensor-state.md).
//
// A sensor gives its values once, with one function for asking, saving, checking and loading, so
// that saving and restoring cannot differ. An implementation library offers it through one more
// optional entry point. A library without it works as before; only a save is refused.
#include <cstddef>
#include <cstdint>
#include <locale>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "hakoniwa/sensor_adapter/force_torque_vibration.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter.hpp"

namespace hakoniwa::sensor_adapter {

/// Version of SensorStateProvider and of the classes in this file.
constexpr std::uint32_t kSensorStateProviderVersion = 1;

enum class StateMode : std::uint32_t {
    ask,    ///< Can it be saved? Nothing is written.
    save,   ///< The values go out.
    check,  ///< The saved values are read and compared. The sensor stays as it is.
    load,   ///< The sensor takes the values. Nothing else happens.
};

enum class StateType : std::uint32_t { u8, u16, u32, u64, s32, s64, f32, f64, boolean };

/// Where the values of one sensor go to or come from. The host implements it.
class IStateIo {
public:
    virtual ~IStateIo() = default;

    virtual StateMode mode() const noexcept = 0;

    /// One value. Its largest valid value is most (unsigned types and boolean; others: ignored).
    /// field is nullptr when there is no place for it now, as when checking a list.
    /// Returns the bits of an integer: the sensor's on asking and saving, the saved ones on checking
    /// and loading. Returns 0 for a floating-point number, and for a value that was refused.
    virtual std::uint64_t value(const char* name, StateType type, void* field, std::uint64_t most) = 0;

    /// size bytes. data is nullptr when there is no place for them now.
    virtual void bytes(const char* name, void* data, std::size_t size) = 0;

    /// The sensor cannot be saved, or the saved values do not fit. May be called several times.
    virtual void refuse(const std::string& reason) = 0;
};

/// Takes the settings of a sensor. The host implements it. Names are unique within the sensor.
class ISettings {
public:
    virtual ~ISettings() = default;
    virtual void integer(const char* name, std::int64_t value) = 0;
    virtual void real(const char* name, double value) = 0;
    virtual void text(const char* name, const std::string& value) = 0;
    /// List length before its members, e.g. "harmonics" then "harmonics.0.order".
    virtual void count(const char* name, std::size_t value) = 0;
};

/// What a sensor keeps under its present configuration.
struct SensorStateInfo {
    const char* type{nullptr};  ///< Names the class and its values, for example "reference/rangefinder".
    std::uint32_t version{1};   ///< Goes up with every change of what the functions do.
    bool noise{false};          ///< noise() has values.
    bool history{false};        ///< Earlier truths change later measurements (delay, filter, play ...).
};

/**
 * @brief The state of one sensor.
 *
 * The host calls state() and, when info().noise is true, noise() with the same mode; it does so
 * for every sensor before it goes on to the next mode. After load of all of them it calls loaded().
 * All calls are between two calls of step().
 */
class ISensorState {
public:
    virtual ~ISensorState() = default;

    virtual SensorStateInfo info() const = 0;

    /// Current inputs a later step can depend on. Give the same names in the same order.
    virtual void settings(ISettings& out) const = 0;

    /// Every value that a later step() or log_values() can depend on, apart from those of noise():
    /// the time of the next step, held readings, random generators, offsets drawn at the start,
    /// history. Also the seed of which the generators are, see loaded().
    virtual void state(IStateIo& io) = 0;

    /// What people may read and change: first the value "seed", then the present drift. The seed is
    /// that of the host's setup, of which a sensor makes the seeds of its generators together with its
    /// name. So the same seed can be given to all sensors.
    virtual void noise(IStateIo& io) { (void)io; }

    /// All values are in. If the seed of noise() is not that of state(), the generators start anew
    /// from the seed of noise(), and drift and offsets keep their values. Also makes what follows
    /// from the sensor's own values.
    virtual void loaded() {}
};

/**
 * @brief What an implementation offers to save and restore its sensors.
 *
 * Separate from SensorAdapterImplementation, which is not changed.
 */
struct SensorStateProvider {
    std::uint32_t version{kSensorStateProviderVersion};
    /// Implementation name: a C identifier, the same as in the entry point name.
    const char* name{nullptr};

    /// The state of an adapter that this implementation created; nullptr: it cannot be saved.
    /// It belongs to the adapter.
    ISensorState* (*find)(ISensorAdapter& adapter){nullptr};
    /// The same for a vibration model. nullptr: none can be saved.
    ISensorState* (*find_vibration)(IForceTorqueVibration& vibration){nullptr};
};

namespace state {

template <class T>
void setting(ISettings& out, const char* name, const T& value)
{
    if constexpr (std::is_integral_v<T> || std::is_enum_v<T>)
        out.integer(name, static_cast<std::int64_t>(value));
    else if constexpr (std::is_floating_point_v<T>)
        out.real(name, value);
    else
        out.text(name, value);
}

/// An optional gives name.present first, then name with the value or T{}.
template <class T>
void setting(ISettings& out, const char* name, const std::optional<T>& value)
{
    setting(out, (std::string(name) + ".present").c_str(), value.has_value());
    setting(out, name, value.value_or(T{}));
}

template <class T>
constexpr StateType type_of()
{
    if constexpr (std::is_enum_v<T>) return type_of<std::underlying_type_t<T>>();
    else if constexpr (std::is_same_v<T, bool>) return StateType::boolean;
    else if constexpr (std::is_same_v<T, float>) return StateType::f32;
    else if constexpr (std::is_same_v<T, double>) return StateType::f64;
    else if constexpr (std::is_unsigned_v<T> && sizeof(T) == 1) return StateType::u8;
    else if constexpr (std::is_unsigned_v<T> && sizeof(T) == 2) return StateType::u16;
    else if constexpr (std::is_unsigned_v<T> && sizeof(T) == 4) return StateType::u32;
    else if constexpr (std::is_unsigned_v<T> && sizeof(T) == 8) return StateType::u64;
    else if constexpr (std::is_signed_v<T> && sizeof(T) == 4) return StateType::s32;
    else {
        static_assert(std::is_signed_v<T> && sizeof(T) == 8, "a state value is a number, a bool or an enum");
        return StateType::s64;
    }
}

/// One value. Returns it as IStateIo::value() does, so use the returned value, not the member, to
/// decide what comes next.
template <class T>
std::uint64_t value(IStateIo& io, const char* name, T& field, std::uint64_t most = UINT64_MAX)
{
    return io.value(name, type_of<T>(), &field, most);
}

/// Text of at most most bytes. Returns the saved text on checking and loading.
inline std::string text(IStateIo& io, const char* name, std::string& field, std::uint64_t most)
{
    const bool reads = io.mode() == StateMode::check || io.mode() == StateMode::load;
    std::uint64_t size = field.size();
    size = io.value(name, StateType::u64, &size, most);
    std::string content = reads ? std::string(size, '\0') : field;
    for (char& c : content) {
        auto byte = static_cast<std::uint8_t>(c);
        c = static_cast<char>(io.value(name, StateType::u8, &byte, UINT8_MAX));
    }
    if (io.mode() == StateMode::load) {
        field = content;
    }
    return content;
}

/// A list of at most most numbers. Returns its length.
template <class T, class Allocator>
std::size_t list(IStateIo& io, const char* name, std::vector<T, Allocator>& field, std::uint64_t most)
{
    static_assert(std::is_arithmetic_v<T> && !std::is_same_v<T, bool>);
    std::uint64_t size = field.size();
    size = io.value(name, StateType::u64, &size, most);
    if (io.mode() == StateMode::load) {
        field.resize(size);
    }
    io.bytes(name, io.mode() == StateMode::check ? nullptr : field.data(), size * sizeof(T));
    return size;
}

/// The C++ standard library that std::normal_distribution and the text of a generator are from.
/// The others draw different numbers from the same seed, and some read each other's text wrongly.
inline const char* random_library()
{
#if defined(_LIBCPP_VERSION)
    return "libc++";
#elif defined(__GLIBCXX__)
    return "libstdc++";
#elif defined(_MSC_VER)
    return "msvc";
#else
    return "unknown";
#endif
}

/// Once in a state with generators, before the first of them.
inline void check_random_library(IStateIo& io)
{
    std::string name = random_library();
    const std::string saved = text(io, "random_library", name, 32);
    if (saved != random_library()) {
        io.refuse("its noise was saved with " + saved + ", this program uses " + random_library());
    }
}

template <class Random, class = void>
struct is_engine : std::false_type {};
template <class Random>
struct is_engine<Random, std::void_t<decltype(Random::state_size)>> : std::true_type {};

/// Some libraries take the place in an engine's words from the text without looking at its range.
template <class Engine>
bool valid_engine(const std::string& content)
{
    std::istringstream in(content);
    in.imbue(std::locale::classic());
    std::uint64_t word = 0;
    for (std::size_t i = 0; i < Engine::state_size; ++i) {
        in >> word;
    }
    if (in && !in.eof()) {
        std::uint64_t place = 0;
        in >> place;
        return in && place <= Engine::state_size;
    }
    return !in.fail();
}

/// An engine with words of state, or a distribution, of <random> with its present state, put back at
/// once. A distribution has the second number of a pair, if it was not used yet.
template <class Random>
void random(IStateIo& io, const char* name, Random& field)
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << field;
    std::string content = out.str();
    content = text(io, name, content, 32768);
    if (io.mode() != StateMode::check && io.mode() != StateMode::load) {
        return;
    }
    Random read = field;
    std::istringstream in(content);
    in.imbue(std::locale::classic());
    bool valid = true;
    if constexpr (is_engine<Random>::value) {
        valid = valid_engine<Random>(content) && (in >> read);
    } else {
        valid = (in >> read) && read.param() == field.param();
    }
    if (!valid || in.peek() != std::char_traits<char>::eof()) {
        io.refuse(std::string("the random numbers of ") + name + " cannot be used");
    } else if (io.mode() == StateMode::load) {
        field = read;
    }
}

}  // namespace state
}  // namespace hakoniwa::sensor_adapter

/**
 * @brief Entry point of an implementation's states: hako_sensor_state_provider_<name>().
 *
 * It has C linkage only to fix its symbol name; it returns a C++ struct.
 */
#define HAKO_SENSOR_STATE_PROVIDER_ENTRY(name) hako_sensor_state_provider_##name

#define HAKO_SENSOR_STATE_PROVIDER_DECLARE(name) \
    extern "C" const ::hakoniwa::sensor_adapter::SensorStateProvider* HAKO_SENSOR_STATE_PROVIDER_ENTRY(name)()

/// Defines the entry point of an implementation whose sensors implement ISensorState themselves.
/// Compile it with the sensors: the search needs their type information.
#define HAKO_SENSOR_STATE_PROVIDER_DEFINE(implementation_name) \
    HAKO_SENSOR_STATE_PROVIDER_DECLARE(implementation_name); \
    extern "C" const ::hakoniwa::sensor_adapter::SensorStateProvider* \
    HAKO_SENSOR_STATE_PROVIDER_ENTRY(implementation_name)() \
    { \
        using namespace ::hakoniwa::sensor_adapter; \
        static const SensorStateProvider provider{ \
            kSensorStateProviderVersion, #implementation_name, \
            [](ISensorAdapter& adapter) { return dynamic_cast<ISensorState*>(&adapter); }, \
            [](IForceTorqueVibration& vibration) { return dynamic_cast<ISensorState*>(&vibration); }}; \
        return &provider; \
    }
