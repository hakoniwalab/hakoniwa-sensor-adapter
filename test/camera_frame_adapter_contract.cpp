// Contract test for a camera rig driven through ICameraFrameSensorAdapter.
#include "hakoniwa/sensor_adapter/camera_frame_sensor_adapter.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace sa = hakoniwa::sensor_adapter;

namespace {

int failures = 0;

bool check(bool condition, const char* what)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", what);
        ++failures;
    }
    return condition;
}

constexpr std::uint32_t kAllOutputs = sa::kRenderRgb | sa::kRenderDepth | sa::kRenderSegmentation;
constexpr std::uint32_t kWidth = 3;
constexpr std::uint32_t kHeight = 2;
constexpr std::size_t kPixels = kWidth * kHeight;
constexpr std::uint32_t kRgbStep = kWidth * 3;
constexpr std::size_t kRgbBytes = kRgbStep * kHeight;
constexpr float kNoDepth = std::numeric_limits<float>::infinity();
constexpr std::uint64_t kPhysicsStepNs = 1'000'000;
constexpr std::uint64_t kUpdateRateHz = 500;
constexpr std::uint64_t kPeriodNs = 1'000'000'000 / kUpdateRateHz;
const std::vector<sa::LogColumn> kNoColumns;

struct Configuration {
    std::uint32_t outputs{kAllOutputs};
    std::uint32_t camera_count{2};
    sa::SegmentationLabel label{sa::SegmentationLabel::kObject};
};

struct ImageStorage {
    std::vector<std::uint8_t> rgb;
    std::vector<float> depth;
    std::vector<std::int32_t> segmentation;
};

template <typename Image, typename Pixel>
void publish(Image& image, const std::vector<Pixel>& pixels, bool capture, std::uint64_t time)
{
    image.updated = capture && !pixels.empty();
    if (image.updated) {
        image.sample_time_ns = time;
        image.width = image.info.width = kWidth;
        image.height = image.info.height = kHeight;
        image.data = pixels.data();
    }
}

class IdealCameraFrame : public sa::ICameraFrameSensorAdapter {
public:
    IdealCameraFrame(const Configuration& config, const sa::CameraFrameAdapterCapabilities& capabilities)
        : capabilities_(capabilities), frames_(config.camera_count), pixels_(config.camera_count)
    {
        for (std::uint32_t i = 0; i < config.camera_count; ++i) {
            auto& frame = frames_[i];
            frame.camera_name = config.camera_count == 1 ? "" : (i == 0 ? "left" : "right");
            frame.outputs = config.outputs;
            if (config.outputs & sa::kRenderRgb) {
                frame.rgb.camera_name = frame.camera_name;
                frame.rgb.step = kRgbStep;
                pixels_[i].rgb.resize(kRgbBytes);
            }
            if (config.outputs & sa::kRenderDepth) pixels_[i].depth.resize(kPixels);
            if (config.outputs & sa::kRenderSegmentation) {
                frame.segmentation.label = config.label;
                pixels_[i].segmentation.resize(kPixels);
            }
        }
    }

    bool step(const sa::CameraSceneTruth& truth, sa::CameraFrames& out, std::string& error) override
    {
        const auto time = truth.pose.sim_time_ns;
        if (time != next_time_ns_) {
            error = "sim_time_ns must advance by physics_step_ns from 0";
            return false;
        }
        for (std::uint32_t i = 0; i < truth.object_count; ++i) {
            if (truth.objects[i].model != "box") {
                error = "unknown model: " + truth.objects[i].model;
                return false;
            }
        }
        if (truth.object_count > kPixels) {
            error = "too many objects for the fake image";
            return false;
        }

        const bool capture = time % kPeriodNs == 0;
        for (std::size_t i = 0; i < frames_.size(); ++i) {
            auto& frame = frames_[i];
            auto& pixels = pixels_[i];
            if (capture) draw(truth, frame.segmentation.label, pixels);
            publish(frame.rgb, pixels.rgb, capture, time);
            publish(frame.depth, pixels.depth, capture, time);
            publish(frame.segmentation, pixels.segmentation, capture, time);
        }
        out = {frames_.data(), static_cast<std::uint32_t>(frames_.size())};
        next_time_ns_ += kPhysicsStepNs;
        return true;
    }

    bool reset(std::string&) override
    {
        next_time_ns_ = 0;
        object_ids_.clear();
        return true;
    }

    const std::vector<sa::LogColumn>& log_columns() const override { return kNoColumns; }
    void log_values(std::vector<double>& values) const override { values.clear(); }
    sa::CameraFrameAdapterCapabilities capabilities() const override { return capabilities_; }

private:
    void draw(const sa::CameraSceneTruth& truth, sa::SegmentationLabel label, ImageStorage& pixels)
    {
        std::fill(pixels.rgb.begin(), pixels.rgb.end(), 0);
        std::fill(pixels.depth.begin(), pixels.depth.end(), kNoDepth);
        std::fill(pixels.segmentation.begin(), pixels.segmentation.end(), -1);

        // Use one pixel per object in input order. Keep only owned names and rendered values.
        for (std::uint32_t i = 0; i < truth.object_count; ++i) {
            const auto& object = truth.objects[i];
            const auto next_id = static_cast<std::int32_t>(1000 + object_ids_.size());
            const auto object_id = object_ids_.try_emplace(object.name, next_id).first->second;
            if (!pixels.rgb.empty()) std::fill_n(pixels.rgb.data() + i * 3, 3, std::uint8_t{128});
            if (!pixels.depth.empty()) {
                pixels.depth[i] = static_cast<float>(object.position_world.x - truth.pose.position_world.x);
            }
            if (!pixels.segmentation.empty()) {
                pixels.segmentation[i] = label == sa::SegmentationLabel::kClass ? 5 : object_id;
            }
        }
    }

    sa::CameraFrameAdapterCapabilities capabilities_;
    std::vector<sa::CameraFrame> frames_;
    std::vector<ImageStorage> pixels_;
    std::map<std::string, std::int32_t> object_ids_;
    std::uint64_t next_time_ns_{0};
};

std::unique_ptr<sa::ICameraFrameSensorAdapter> create(const Configuration& config, std::string& error,
                                                     std::uint32_t supported_outputs = kAllOutputs)
{
    sa::CameraFrameAdapterCapabilities capabilities{};
    capabilities.outputs = supported_outputs;
    capabilities.max_cameras = 2;
    capabilities.scene_objects = true;
    capabilities.object_labels = capabilities.class_labels = (supported_outputs & sa::kRenderSegmentation) != 0;
    capabilities.deterministic_with_seed = true;
    if (config.outputs & ~capabilities.outputs) {
        error = "unsupported camera output";
        return nullptr;
    }
    if (config.camera_count == 0 || config.camera_count > capabilities.max_cameras) {
        error = "camera count is outside the supported range";
        return nullptr;
    }
    return std::make_unique<IdealCameraFrame>(config, capabilities);
}

sa::CameraSceneTruth at(std::uint64_t step)
{
    sa::CameraSceneTruth truth{};
    truth.pose = {step * kPhysicsStepNs, {1, 0, 0}, {}};
    return truth;
}

void creation_errors()
{
    std::string error;
    Configuration config{sa::kRenderRgb};
    const auto adapter = create(config, error, sa::kRenderRgb);
    if (!check(adapter != nullptr, "create a rig that supports only RGB")) return;
    const auto capabilities = adapter->capabilities();
    check(capabilities.outputs == sa::kRenderRgb, "the rig declares only RGB");
    config.outputs |= sa::kRenderDepth;
    error.clear();
    check(!create(config, error, capabilities.outputs) && !error.empty(), "an unsupported output is a creation error");

    config.outputs = sa::kRenderRgb;
    config.camera_count = capabilities.max_cameras + 1;
    error.clear();
    check(!create(config, error, capabilities.outputs) && !error.empty(), "too many cameras is a creation error");
}

template <typename Image>
bool has_layout(const Image& image, std::uint32_t outputs, sa::RenderOutput output)
{
    if (outputs & output) return image.data && image.width == kWidth && image.height == kHeight;
    return !image.data && !image.updated;
}

bool check_rig(const sa::CameraFrames& frames, std::uint32_t outputs)
{
    if (!check(frames.frames && frames.count == 2, "a two-camera rig returns two frames")) return false;
    for (std::uint32_t i = 0; i < frames.count; ++i) {
        const auto& frame = frames.frames[i];
        if (!check(frame.camera_name == (i == 0 ? "left" : "right"), "each frame identifies its camera")
            || !check(frame.outputs == outputs, "the frame reports the configured outputs")
            || !check(has_layout(frame.rgb, outputs, sa::kRenderRgb), "RGB layout or empty image")
            || !check(has_layout(frame.depth, outputs, sa::kRenderDepth), "depth layout or empty image")
            || !check(has_layout(frame.segmentation, outputs, sa::kRenderSegmentation), "segmentation layout or empty image")) {
            return false;
        }
    }
    return true;
}

void selected_outputs()
{
    const std::uint32_t selections[] = {sa::kRenderRgb, sa::kRenderDepth | sa::kRenderSegmentation};
    for (const auto outputs : selections) {
        std::string error;
        const auto adapter = create({outputs, 2, sa::SegmentationLabel::kClass}, error);
        if (!check(adapter != nullptr, "create a rig with selected outputs")) return;
        const sa::SceneObject box{"box-a", "box", {3.5, 0, 0}, {}};
        auto truth = at(0);
        truth.objects = &box;
        truth.object_count = 1;
        sa::CameraFrames frames{};
        if (!check(adapter->step(truth, frames, error), "capture the selected outputs") || !check_rig(frames, outputs)) return;
        if (outputs & sa::kRenderSegmentation) {
            for (std::uint32_t i = 0; i < frames.count; ++i) {
                const auto& image = frames.frames[i].segmentation;
                check(image.label == sa::SegmentationLabel::kClass && image.data[0] == 5,
                      "segmentation uses the configured class label");
            }
        }
    }
}

void check_timing(const sa::CameraFrames& frames, bool updated, std::uint64_t time)
{
    for (std::uint32_t i = 0; i < frames.count; ++i) {
        const auto& frame = frames.frames[i];
        check(frame.rgb.updated == updated && frame.depth.updated == updated && frame.segmentation.updated == updated,
              "all images agree on whether the step captures");
        check(frame.rgb.sample_time_ns == time && frame.depth.sample_time_ns == time && frame.segmentation.sample_time_ns == time,
              "all images have the last capture time");
    }
}

template <typename Pixel>
struct ImageSnapshot {
    ImageSnapshot(const Pixel* data, std::size_t count) : address(data), pixels(data, data + count) {}

    bool matches(const Pixel* data) const
    {
        return data == address && std::equal(pixels.begin(), pixels.end(), data);
    }

    const Pixel* address;
    std::vector<Pixel> pixels;
};

struct FrameSnapshot {
    ImageSnapshot<std::uint8_t> rgb;
    ImageSnapshot<float> depth;
    ImageSnapshot<std::int32_t> segmentation;
};

void capture_and_hold()
{
    std::string error;
    const auto adapter = create({}, error);
    if (!check(adapter != nullptr, "create a rig with all outputs")) return;
    check(adapter->capabilities().scene_objects, "the rig declares scene object support");
    sa::CameraFrames frames{};
    if (!check(adapter->step(at(0), frames, error), "step 0 captures") || !check_rig(frames, kAllOutputs)) return;
    check_timing(frames, true, 0);
    if (!check(adapter->step(at(1), frames, error), "step 1 holds") || !check_rig(frames, kAllOutputs)) return;
    check_timing(frames, false, 0);

    {
        const std::vector<sa::SceneObject> objects{
            {"box-a", "box", {3.5, 0, 0}, {}},
            {"box-b", "box", {5, 0, 0}, {}},
        };
        auto truth = at(2);
        truth.objects = objects.data();
        truth.object_count = static_cast<std::uint32_t>(objects.size());
        if (!check(adapter->step(truth, frames, error), "step 2 captures the host objects")) return;
    }  // The host frees its object array before the next step.

    if (!check_rig(frames, kAllOutputs)) return;
    check_timing(frames, true, at(2).pose.sim_time_ns);
    std::vector<FrameSnapshot> captured;
    for (std::uint32_t i = 0; i < frames.count; ++i) {
        const auto& frame = frames.frames[i];
        check(frame.rgb.step == frame.rgb.width * 3, "RGB is packed rgb8");
        check(frame.depth.depth_type == sa::DepthType::kPlanar && frame.depth.data[0] == 2.5F
                  && frame.depth.data[1] == 4.0F && frame.depth.data[2] == kNoDepth,
              "depth is planar metres with positive infinity for a miss");
        check(frame.segmentation.label == sa::SegmentationLabel::kObject && frame.segmentation.data[0] == 1000
                  && frame.segmentation.data[1] == 1001 && frame.segmentation.data[2] == -1,
              "segmentation shows both object IDs and the background label");
        captured.push_back({{frame.rgb.data, kRgbBytes}, {frame.depth.data, kPixels}, {frame.segmentation.data, kPixels}});
    }

    if (!check(adapter->step(at(3), frames, error), "step 3 holds after the host frees its objects")
        || !check_rig(frames, kAllOutputs)) return;
    check_timing(frames, false, at(2).pose.sim_time_ns);
    for (std::uint32_t i = 0; i < frames.count; ++i) {
        const auto& frame = frames.frames[i];
        check(captured[i].rgb.matches(frame.rgb.data), "held RGB keeps its pointer and pixels");
        check(captured[i].depth.matches(frame.depth.data), "held depth keeps its pointer and pixels");
        check(captured[i].segmentation.matches(frame.segmentation.data), "held segmentation keeps its pointer and pixels");
    }

    error.clear();
    check(!adapter->step(at(3), frames, error) && !error.empty(), "a repeated time is an error");
    const sa::SceneObject box{"box-b", "box", {5, 0, 0}, {}};
    auto truth = at(4);
    truth.objects = &box;
    truth.object_count = 1;
    if (!check(adapter->step(truth, frames, error), "the repeated time does not consume step 4")
        || !check_rig(frames, kAllOutputs)) return;
    check_timing(frames, true, at(4).pose.sim_time_ns);
    for (std::uint32_t i = 0; i < frames.count; ++i) {
        const auto& segmentation = frames.frames[i].segmentation;
        check(segmentation.data[0] == 1001 && segmentation.data[1] == -1,
              "the remaining object keeps its ID and the old pixel is cleared");
    }

    const sa::SceneObject unknown{"unknown", "unlisted-model", {}, {}};
    truth = at(5);
    truth.objects = &unknown;
    truth.object_count = 1;
    error.clear();
    check(!adapter->step(truth, frames, error) && error.find(unknown.model) != std::string::npos,
          "an unknown model is an error naming the model");

    if (!check(adapter->reset(error), "reset succeeds")) return;
    if (!check(adapter->step(at(0), frames, error), "the first step after reset is at time 0")
        || !check_rig(frames, kAllOutputs)) return;
    check_timing(frames, true, 0);
}

}  // namespace

int main()
{
    creation_errors();
    selected_outputs();
    capture_and_hold();
    if (failures == 0) std::printf("camera_frame_adapter_contract: OK\n");
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
