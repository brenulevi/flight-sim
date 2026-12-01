#include "frame_trace.h"

#include <cstdlib>
#include <iomanip>
#include <locale>
#include <stdexcept>
#include <string>

#include <glad/gl.h>

namespace
{
    template<class Duration>
    double milliseconds(Duration duration)
    {
        return std::chrono::duration<double, std::milli>(duration).count();
    }
}

thread_local FrameTrace* FrameTrace::active_ = nullptr;

FrameTrace::FrameTrace()
{
    const char* path = std::getenv("MINE_FLIGHT_FRAME_TRACE");
    if (!path || !*path) return;
    output_.open(path);
    if (!output_) throw std::runtime_error("Could not open frame trace: " + std::string(path));
    output_.imbue(std::locale::classic());
    output_ << std::fixed << std::setprecision(3)
            << "frame,width,height,frame_ms,update_ms,physics_ms,jolt_ms,aircraft_crush_ms,damage_ms,crater_ms,"
               "collider_stream_ms,terrain_stream_ms,particle_sim_ms,render_submit_ms,"
               "particle_submit_ms,swap_ms,events_ms,gpu_render_ms,gpu_particles_ms,"
               "sprites,voxels,impacts\n";

    GLint timestampBits = 0;
    glGetQueryiv(GL_TIMESTAMP, GL_QUERY_COUNTER_BITS, &timestampBits);
    gpuSupported_ = timestampBits > 0;
    if (gpuSupported_)
        for (auto& frame : frames_) glGenQueries(GpuMarkCount, frame.queries.data());
}

FrameTrace::~FrameTrace()
{
    if (active_ == this) active_ = nullptr;
    while (written_ < count_) write(written_++);
    if (gpuSupported_)
        for (const auto& frame : frames_) glDeleteQueries(GpuMarkCount, frame.queries.data());
}

void FrameTrace::begin(int width, int height)
{
    if (!output_.is_open()) return;
    if (count_ - written_ == frames_.size()) write(written_++);
    current_ = &frames_[count_ % frames_.size()];
    const auto queries = current_->queries;
    *current_ = Frame{.queries = queries, .width = width, .height = height};
    start_ = Clock::now();
    active_ = this;
}

void FrameTrace::end()
{
    if (!current_) return;
    current_->duration = milliseconds(Clock::now() - start_);
    ++count_;
    current_ = nullptr;
    active_ = nullptr;
}

void FrameTrace::gpuMark(GpuMark mark)
{
    if (!active_ || !active_->gpuSupported_) return;
    auto& frame = *active_->current_;
    glQueryCounter(frame.queries[mark], GL_TIMESTAMP);
    if (mark == RenderEnd) frame.gpuComplete = true;
}

void FrameTrace::particles(std::size_t sprites, std::size_t voxels)
{
    if (!active_) return;
    active_->current_->sprites += sprites;
    active_->current_->voxels += voxels;
}

void FrameTrace::impact()
{
    if (active_) ++active_->current_->impacts;
}

FrameTrace::Scope::Scope(Stage stage) : trace_(active_), stage_(stage)
{
    if (trace_) start_ = Clock::now();
}

FrameTrace::Scope::~Scope()
{
    if (trace_) trace_->current_->cpu[stage_] += milliseconds(Clock::now() - start_);
}

void FrameTrace::write(std::uint64_t index)
{
    const auto& frame = frames_[index % frames_.size()];
    output_ << index + 1 << ',' << frame.width << ',' << frame.height << ',' << frame.duration;
    for (const auto value : frame.cpu) output_ << ',' << value;
    output_ << ',';
    GLuint available = GL_FALSE;
    if (frame.gpuComplete)
        glGetQueryObjectuiv(frame.queries[RenderEnd], GL_QUERY_RESULT_AVAILABLE, &available);
    if (available == GL_TRUE)
    {
        std::array<GLuint64, GpuMarkCount> timestamps{};
        for (std::size_t mark = 0; mark < timestamps.size(); ++mark)
            glGetQueryObjectui64v(frame.queries[mark], GL_QUERY_RESULT, &timestamps[mark]);
        output_ << (timestamps[RenderEnd] - timestamps[RenderStart]) / 1e6 << ','
                << (timestamps[ParticlesEnd] - timestamps[ParticlesStart]) / 1e6;
    }
    else output_ << ',';
    output_ << ',' << frame.sprites << ',' << frame.voxels << ',' << frame.impacts << '\n';
}
