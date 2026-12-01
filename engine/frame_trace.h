#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>

class FrameTrace
{
public:
    enum Stage
    {
        Update, Physics, PhysicsSolver, AircraftCrush, Damage, Crater, ColliderStreaming, TerrainStreaming, ParticleSimulation,
        Render, ParticleSubmission, Swap, Events, StageCount
    };
    enum GpuMark { RenderStart, ParticlesStart, ParticlesEnd, RenderEnd, GpuMarkCount };

    FrameTrace();
    ~FrameTrace();
    FrameTrace(const FrameTrace&) = delete;
    FrameTrace& operator=(const FrameTrace&) = delete;

    void begin(int width, int height);
    void end();
    static void gpuMark(GpuMark mark);
    static void particles(std::size_t sprites, std::size_t voxels);
    static void impact();

    class Scope
    {
    public:
        explicit Scope(Stage stage);
        ~Scope();
        Scope(const Scope&) = delete;
        Scope& operator=(const Scope&) = delete;

    private:
        FrameTrace* trace_;
        Stage stage_;
        std::chrono::steady_clock::time_point start_;
    };

private:
    using Clock = std::chrono::steady_clock;
    struct Frame
    {
        std::array<double, StageCount> cpu{};
        std::array<unsigned int, GpuMarkCount> queries{};
        std::size_t sprites = 0, voxels = 0, impacts = 0;
        int width = 0, height = 0;
        double duration = 0;
        bool gpuComplete = false;
    };

    void write(std::uint64_t index);
    static thread_local FrameTrace* active_;
    std::ofstream output_;
    std::array<Frame, 16> frames_{};
    Frame* current_ = nullptr;
    std::uint64_t count_ = 0;
    std::uint64_t written_ = 0;
    Clock::time_point start_;
    bool gpuSupported_ = false;
};
