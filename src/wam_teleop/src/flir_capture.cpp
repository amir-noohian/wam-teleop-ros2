#include <Spinnaker.h>
#include <SpinGenApi/SpinnakerGenApi.h>

#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
volatile std::sig_atomic_t stopping = 0;

void requestStop(int) {
    stopping = 1;
}

// Native little-endian header, followed by tightly packed BGR8 rows.
struct FrameHeader {
    uint64_t monotonic_ns;
    uint32_t width;
    uint32_t height;
};
static_assert(sizeof(FrameHeader) == 16, "Unexpected FLIR frame header layout");

void capture(Spinnaker::Camera& camera) {
    namespace GenApi = Spinnaker::GenApi;
    camera.Init();
    camera.TriggerMode.SetValue(Spinnaker::TriggerMode_Off);
    camera.AcquisitionMode.SetValue(Spinnaker::AcquisitionMode_Continuous);
    GenApi::CEnumerationPtr buffers = camera.GetTLStreamNodeMap().GetNode("StreamBufferHandlingMode");
    if (GenApi::IsWritable(buffers)) {
        const auto newest = buffers->GetEntryByName("NewestOnly");
        if (GenApi::IsReadable(newest)) {
            buffers->SetIntValue(newest->GetValue());
        }
    }
    camera.BeginAcquisition();

    Spinnaker::ImageProcessor processor;
    processor.SetColorProcessing(Spinnaker::SPINNAKER_COLOR_PROCESSING_ALGORITHM_HQ_LINEAR);
    while (!stopping) {
        auto raw = camera.GetNextImage(1500);
        const uint64_t stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        Spinnaker::ImagePtr converted;
        try {
            if (!raw->IsIncomplete()) {
                converted = processor.Convert(raw, Spinnaker::PixelFormat_BGR8);
            }
        } catch (...) {
            raw->Release();
            throw;
        }
        raw->Release();
        if (!converted) {
            continue;
        }

        const size_t width = converted->GetWidth();
        const size_t height = converted->GetHeight();
        const size_t stride = converted->GetStride();
        if (width == 0 || height == 0 || width > UINT32_MAX || height > UINT32_MAX ||
            stride < width * 3 || converted->GetImageSize() < (height - 1) * stride + width * 3) {
            throw std::runtime_error("Spinnaker returned an invalid BGR8 image layout");
        }
        const FrameHeader header{stamp, static_cast<uint32_t>(width), static_cast<uint32_t>(height)};
        const auto* data = static_cast<const char*>(converted->GetData());
        std::cout.write(reinterpret_cast<const char*>(&header), sizeof(header));
        if (stride == width * 3) {
            std::cout.write(data, stride * height);
        } else {
            for (size_t row = 0; row < height && std::cout; ++row) {
                std::cout.write(data + row * stride, width * 3);
            }
        }
        if (!std::cout.flush()) {
            break;
        }
    }
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: flir_capture --list | auto | CAMERA_SERIAL\n";
        return 2;
    }

    const std::string selection = argv[1];
    std::signal(SIGTERM, requestStop);
    std::signal(SIGINT, requestStop);
    std::signal(SIGPIPE, SIG_IGN);
    std::ios::sync_with_stdio(false);

    auto system = Spinnaker::System::GetInstance();
    auto cameras = system->GetCameras();
    Spinnaker::CameraPtr camera;
    int result = 0;
    try {
        if (cameras.GetSize() == 0) {
            throw std::runtime_error("No FLIR camera found by Spinnaker");
        }
        if (selection == "--list") {
            for (unsigned i = 0; i < cameras.GetSize(); ++i) {
                std::cout << cameras.GetByIndex(i)->TLDevice.DeviceSerialNumber.GetValue() << '\n';
            }
        } else {
            if (selection == "auto" && cameras.GetSize() != 1) {
                throw std::runtime_error("Multiple FLIR cameras found. Select one by serial number.");
            }
            camera = selection == "auto" ? cameras.GetByIndex(0) : cameras.GetBySerial(selection);
            capture(*camera);
        }
    } catch (const std::exception& error) {
        if (!stopping) {
            std::cerr << "FLIR capture: " << error.what() << '\n';
            result = 1;
        }
    }

    try {
        if (camera && camera->IsStreaming()) {
            camera->EndAcquisition();
        }
        if (camera && camera->IsInitialized()) {
            camera->DeInit();
        }
    } catch (const std::exception& error) {
        std::cerr << "FLIR shutdown: " << error.what() << '\n';
        result = 1;
    }
    camera = nullptr;
    cameras.Clear();
    system->ReleaseInstance();
    return result;
}
