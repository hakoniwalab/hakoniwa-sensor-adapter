#pragma once

// In-memory checks for one sensor. The two streams are independent so that a test
// can change the seed without changing the state of the generator.
#include <cstring>
#include <stdexcept>
#include <string_view>
#include <utility>

#include "hakoniwa/sensor_adapter/sensor_state.hpp"

namespace hakoniwa::sensor_adapter::state_test {

using Bytes = std::vector<std::byte>;

struct Result {
    Bytes bytes;
    std::vector<std::string> refusals;

    explicit operator bool() const { return refusals.empty(); }

    void require() const
    {
        if (!refusals.empty()) throw std::runtime_error(refusals.front());
    }
};

namespace detail {

constexpr std::uint32_t bytes_tag = UINT32_MAX;

inline std::size_t width(StateType type)
{
    switch (type) {
    case StateType::boolean:
    case StateType::u8: return 1;
    case StateType::u16: return 2;
    case StateType::u32:
    case StateType::s32:
    case StateType::f32: return 4;
    case StateType::u64:
    case StateType::s64:
    case StateType::f64: return 8;
    }
    return 0;
}

inline void append(Bytes& out, const void* data, std::size_t size)
{
    if (size == 0) return;
    const auto* first = static_cast<const std::byte*>(data);
    out.insert(out.end(), first, first + size);
}

struct Entry {
    std::uint32_t tag;
    std::string_view name;
    std::size_t offset;
    std::size_t size;
};

inline bool read_entry(const Bytes& in, std::size_t& pos, Entry& entry)
{
    std::uint64_t name_size, size;
    if (pos > in.size()) return false;
    if (in.size() - pos < sizeof(entry.tag) + sizeof(name_size) + sizeof(size)) return false;
    std::memcpy(&entry.tag, in.data() + pos, sizeof(entry.tag));
    pos += sizeof(entry.tag);
    std::memcpy(&name_size, in.data() + pos, sizeof(name_size));
    pos += sizeof(name_size);
    std::memcpy(&size, in.data() + pos, sizeof(size));
    pos += sizeof(size);
    if (name_size > in.size() - pos) return false;
    entry.name = {reinterpret_cast<const char*>(in.data() + pos), static_cast<std::size_t>(name_size)};
    pos += name_size;
    if (size > in.size() - pos) return false;
    entry.offset = pos;
    entry.size = static_cast<std::size_t>(size);
    pos += size;
    return true;
}

template <class T>
std::uint64_t bits(const void* data)
{
    T value;
    std::memcpy(&value, data, sizeof(value));
    return value;
}

}  // namespace detail

class Io final : public IStateIo {
public:
    explicit Io(StateMode mode, const Bytes& input) : mode_(mode), input_(input) {}
    Io(StateMode, Bytes&&) = delete;

    StateMode mode() const noexcept override { return mode_; }

    void refuse(const std::string& reason) override { result_.refusals.push_back(reason); }

    std::uint64_t value(const char* name, StateType type, void* field, std::uint64_t most) override
    {
        const auto size = detail::width(type);
        if (size == 0) {
            refuse(std::string(name) + ": unknown type");
            return 0;
        }
        std::uint8_t boolean = 0;
        const void* data = field;
        if (!reads() && type == StateType::boolean && field) {
            boolean = *static_cast<bool*>(field);
            data = &boolean;
        }
        data = entry(name, static_cast<std::uint32_t>(type), data, size);
        if (!data) return 0;

        std::uint64_t value = 0;
        if (type != StateType::f32 && type != StateType::f64) {
            switch (size) {
            case 1: value = detail::bits<std::uint8_t>(data); break;
            case 2: value = detail::bits<std::uint16_t>(data); break;
            case 4: value = detail::bits<std::uint32_t>(data); break;
            case 8: value = detail::bits<std::uint64_t>(data); break;
            }
            if (type == StateType::boolean && most > 1) most = 1;
            if (type != StateType::s32 && type != StateType::s64 && value > most) {
                refuse(std::string(name) + ": value exceeds " + std::to_string(most));
                return 0;
            }
        }
        if (mode_ == StateMode::load) {
            if (type == StateType::boolean) {
                *static_cast<bool*>(field) = value != 0;
            } else {
                std::memcpy(field, data, size);
            }
        }
        return value;
    }

    void bytes(const char* name, void* data, std::size_t size) override
    {
        const void* source = entry(name, detail::bytes_tag, data, size);
        if (source && size && mode_ == StateMode::load) std::memcpy(data, source, size);
    }

    Result finish()
    {
        if (result_ && reads() && pos_ != input_.size()) refuse("trailing entries");
        return std::move(result_);
    }

private:
    bool reads() const { return mode_ == StateMode::check || mode_ == StateMode::load; }

    const void* entry(const char* name, std::uint32_t tag, const void* field, std::size_t size)
    {
        if (!result_) return nullptr;
        if (!field && size && mode_ != StateMode::check) {
            refuse(std::string(name) + ": missing field");
            return nullptr;
        }
        if (reads()) {
            detail::Entry saved;
            if (!detail::read_entry(input_, pos_, saved)) {
                refuse(std::string(name) + ": truncated entry");
            } else if (saved.name != name) {
                refuse(std::string(name) + ": wrong name or order");
            } else if (saved.tag != tag) {
                refuse(std::string(name) + ": wrong type");
            } else if (saved.size != size) {
                refuse(std::string(name) + ": wrong size");
            } else {
                return input_.data() + saved.offset;
            }
            return nullptr;
        }
        if (mode_ == StateMode::save) {
            const std::uint64_t name_size = std::strlen(name);
            const std::uint64_t length = size;
            auto& out = result_.bytes;
            detail::append(out, &tag, sizeof(tag));
            detail::append(out, &name_size, sizeof(name_size));
            detail::append(out, &length, sizeof(length));
            detail::append(out, name, name_size);
            detail::append(out, field, size);
        }
        return field;
    }

    StateMode mode_;
    const Bytes& input_;
    std::size_t pos_{0};
    Result result_;
};

inline Result run(ISensorState& sensor, StateMode mode, const Bytes& input, bool noise)
{
    Io io(mode, input);
    if (noise) sensor.noise(io);
    else sensor.state(io);
    return io.finish();
}

inline Result ask(ISensorState& sensor, bool noise = false)
{
    return run(sensor, StateMode::ask, {}, noise);
}

inline Result save(ISensorState& sensor, bool noise = false)
{
    return run(sensor, StateMode::save, {}, noise);
}

inline Result check(ISensorState& sensor, const Bytes& bytes, bool noise = false)
{
    return run(sensor, StateMode::check, bytes, noise);
}

inline Result load(ISensorState& sensor, const Bytes& bytes, bool noise = false)
{
    return run(sensor, StateMode::load, bytes, noise);
}

inline void loaded(ISensorState& sensor) { sensor.loaded(); }

inline bool replace_seed(Bytes& noise, std::uint64_t seed)
{
    std::size_t pos = 0;
    detail::Entry first;
    if (!detail::read_entry(noise, pos, first) || first.name != "seed") return false;
    auto* field = noise.data() + first.offset;
    const auto replace = [&](auto value) {
        if (first.size != sizeof(value) || value != seed) return false;
        std::memcpy(field, &value, sizeof(value));
        return true;
    };
    switch (static_cast<StateType>(first.tag)) {
    case StateType::u8: return replace(static_cast<std::uint8_t>(seed));
    case StateType::u16: return replace(static_cast<std::uint16_t>(seed));
    case StateType::u32: return replace(static_cast<std::uint32_t>(seed));
    case StateType::u64: return replace(seed);
    default: return false;
    }
}

template <class T>
bool identical(const std::vector<T>& a, const std::vector<T>& b)
{
    static_assert(std::is_same_v<T, double> || std::is_same_v<T, std::byte> || std::is_same_v<T, std::uint8_t>);
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0);
}

// make() returns a fresh sensor. step(sensor, index) supplies the same truth for each
// instance and returns the sample and log values as doubles or bytes.
template <class Make, class Step, class Find>
void check_restore(Make make, Step step, Find find, std::size_t before, std::size_t after)
{
    auto control = make();
    auto original = make();
    auto restored = make();
    auto* source = find(*original);
    auto* target = find(*restored);
    if (!source || !target) throw std::runtime_error("missing sensor state");
    const bool noise = source->info().noise;
    for (std::size_t i = 0; i < before; ++i) {
        const auto expected = step(*control, i);
        if (!identical(expected, step(*original, i))) {
            throw std::runtime_error("different initial samples at step " + std::to_string(i));
        }
    }

    ask(*source).require();
    if (noise) ask(*source, true).require();
    const auto state = save(*source);
    state.require();
    Result random;
    if (noise) {
        random = save(*source, true);
        random.require();
    }
    check(*source, state.bytes).require();
    if (noise) check(*source, random.bytes, true).require();
    check(*target, state.bytes).require();
    if (noise) check(*target, random.bytes, true).require();
    load(*target, state.bytes).require();
    if (noise) load(*target, random.bytes, true).require();
    loaded(*target);

    const auto same_save = [&](bool part, const Bytes& expected) {
        const auto copy = save(*target, part);
        copy.require();
        if (copy.bytes != expected) throw std::runtime_error("SST-030: different saved values");
    };
    same_save(false, state.bytes);
    if (noise) same_save(true, random.bytes);

    for (std::size_t i = before; i < before + after; ++i) {
        const auto expected = step(*control, i);
        if (!identical(expected, step(*original, i))) {
            throw std::runtime_error("SST-020: changed sample at step " + std::to_string(i));
        }
        if (!identical(expected, step(*restored, i))) {
            throw std::runtime_error("SST-010: different sample at step " + std::to_string(i));
        }
    }
}

}  // namespace hakoniwa::sensor_adapter::state_test
